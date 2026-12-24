"""시뮬레이션에서 측정한 상태를 바탕으로 차체의 주행과 정지를 조정한다."""
import math
import copy
import time
from concurrent.futures import ThreadPoolExecutor,CancelledError
import numpy as np

from follower import Follower
from planner import NAMES, SearchLimit, cbs, low_level, first_conflict, reserve_grid_paths, point_segment, separation

ZERO = [(0.,0.),(0.,0.)]


class Observations:
    def __init__(self, mission):
        self.m=mission
        self.seen={}
        self.marked=self.cleared=self.expired=self.peer_hits=0
        self.watermark=-math.inf

    def update(self,now,scans,peers):
        """scan = (time, world origin xy, world horizontal ray vectors, ranges)."""
        # Fuse readings in timestamp order. A delayed scan must never resurrect
        # an obstacle already cleared by a newer scan from the other robot.
        for stamp in sorted({s[0] for s in scans}):
            if stamp<self.watermark:
                continue
            batch=[(i,s) for i,s in enumerate(scans) if s[0]==stamp]
            self.fuse(now,batch,peers)
            self.watermark=stamp

    def fuse(self,now,batch,peers):
        m=self.m
        hits={}
        cleared=set()
        for i,(stamp,origin,directions,ranges) in batch:
            ranges=np.asarray(ranges)
            valid=np.isfinite(ranges)&(ranges>=.05)&(ranges<=7.)
            endpoints=np.asarray(origin)+directions[valid]*ranges[valid,None]
            peer=np.asarray(peers[1-i][:2])
            if getattr(m,"raycast_owners_known",False):
                peer_hits=np.zeros(len(endpoints),dtype=bool)
            elif m.case.get("packing"):
                from local_geometry import extent,TRAVEL_PADDING
                h=peers[1-i][2]
                axes=np.array([[math.cos(h),-math.sin(h)],[math.sin(h),math.cos(h)]])
                local=(endpoints-peer)@axes
                lo,hi=extent(m.models[1-i],m.envelopes.cargo[1-i])
                peer_hits=np.all((local>=lo-TRAVEL_PADDING)&(local<=hi+TRAVEL_PADDING),axis=1)
            else:
                peer_hits=np.linalg.norm(endpoints-peer,axis=1)<=m.radii[1-i]
            self.peer_hits+=int(peer_hits.sum())
            cells=(m.navigation_grid.indices(endpoints[~peer_hits]) if getattr(m,"navigation_grid",None)
                   else np.floor(endpoints[~peer_hits]/m.cell).astype(int))
            for x,y in set(map(tuple,cells)):
                center=tuple(m.observation_centers((x,y)))
                if m.static_edge(center,center,.13):
                    hits[x,y]=max(hits.get((x,y),-math.inf),stamp)
            # Only later, unobstructed beams may clear an old hit. Invalid/self beams do not clear.
            if self.seen:
                yaw0=math.atan2(directions[0,1],directions[0,0])
                step=math.remainder(math.atan2(directions[-1,1],directions[-1,0])-yaw0,2*math.pi)
                sign=-1 if step>0 else 1  # TiM field of view is 270 degrees
                delta=math.radians(270)/(len(ranges)-1)
                for cell,last in self.seen.items():
                    if stamp<=last:
                        continue
                    vector=m.observation_centers(cell)-origin
                    dist=np.linalg.norm(vector)
                    if dist>7.9:
                        continue
                    k=round(((sign*(math.atan2(vector[1],vector[0])-yaw0))%(2*math.pi))/delta)
                    if 0<=k<len(ranges) and ranges[k]>dist+m.cell*math.sqrt(2):
                        cleared.add(cell)
        for cell in set(self.seen)-hits.keys():
            if cell in cleared:
                del self.seen[cell]
                self.cleared+=1
            elif now-self.seen[cell]>m.cfg["observation_ttl_s"]:
                del self.seen[cell]
                self.expired+=1
        self.marked+=len(hits.keys()-self.seen.keys())
        self.seen.update(hits)
        m.dynamic=set(self.seen)


class Coordinator:
    def __init__(self,m):
        self.m=m
        self.obs=Observations(m)
        self.states=["STARTING"]*2
        self.plan=None
        self.requested_goals=None
        self.plan_timings=[]
        self.pending=None
        self.pool=None
        self.revision=0
        self.resume_gates={}
        self.current_poses=None
        self.last_safety_failure=None
        self.failed_reentries={}
        self.pending_entries={}
        self.persistent_block=None
        self.blocked_actor=None
        self.dock_adjustments={}
        self.settled_edges={}
        self.edge_clock={}
        self.events=[]
        self.history=[]
        self.retry_at=0.
        self.last=None
        self.max_late=0.
        self.max_progress_lag=0.
        self.replans=0
        self.arrival=[None,None]
        self.followers=[Follower(),Follower()]
        self.progress=[None,None]
        self.scan_stamps=None
        self.attempted=None
        self.wait_open=[None,None]
        self.follow_wait=[None,None]
        self.wait_edges=[]
        self.retained_search_wall_s=0.
        self.wait_intervals=[]
        self.resource_wait={}
        self.wait_geometry={}
        self.temp_holds={}
        self.reopened_carton_approach=None
        self.retained=None
        self.wait_seconds=[0.,0.]
        self.advance_blocks={}

    def settled_pose(self,i):
        if not self.plan: return None
        entry=self.settled_edges.get(i)
        if entry and entry[0]==(self.epoch,self.slot): return entry[1]
        return None

    def close(self):
        self.revision+=1
        if self.pool is not None:
            self.pool.shutdown(wait=True,cancel_futures=True)
            self.pool=None

    def event(self,now,reason):
        self.events.append([round(now,3),reason])
        print(f"MAPF {now:.2f} {reason}",flush=True)

    def workspace_key(self):
        env=self.m.envelopes
        def box(region):
            return None if region is None else tuple(np.asarray(region).ravel())
        return (box(env.station_work),*(box(region) for region in env.workspace))

    def plan_packing(self,now,poses):
        """별도 스레드에서 경로를 탐색하고 물리 엔진은 원래 스레드에서 실행한다."""
        m=self.m
        for i,(source,*_) in list(m.envelopes.recovery_entries.items()):
            p=poses[i]
            if m.snap(*p[:2],math.degrees(p[2]))!=source:
                del m.envelopes.recovery_entries[i]
        signature=(self.revision,m.version,tuple(m.goals),frozenset(m.dynamic),tuple(m.envelopes.cargo),self.workspace_key(),
                   getattr(m.envelopes,"initial_egress_cell",None),
                   getattr(m.envelopes,"initial_egress_rejected",frozenset()))
        if self.pool is None:
            self.pool=ThreadPoolExecutor(1,thread_name_prefix="packing_cbs")
            isolated=copy.copy(m)
            isolated.envelopes=copy.copy(m.envelopes)
            isolated.envelopes.m=isolated
            isolated.packing_step=isolated.envelopes.step
            isolated.clear_for=isolated.envelopes.clear
            self.grid_worker=Coordinator(isolated)
        if self.pending is None:
            env=m.envelopes
            for i,(a,b,goal,cargo) in list(self.pending_entries.items()):
                env.recovery_entries.pop(i,None)
                if i in m.holds or goal!=m.goals[i] or cargo!=env.cargo[i]:
                    del self.pending_entries[i]
                    continue
                source=env.recovery_source(i,poses[i],a,b)
                begin=m.snap(*a[:2],math.degrees(a[2]))
                end=m.snap(*b[:2],math.degrees(b[2]))
                entries=env.alternate_entries(i,poses[i],poses[1-i],source,end if source==begin else None) if source is not None else ()
                if entries:
                    env.recovery_entries[i]=source,entries,tuple(poses[i])
                else:
                    # No safe transfer from the newly measured stop: keep the
                    # original swept booking for the existing recovery/stop logic.
                    self.resume_gates[i]=(a,b)
                    del self.pending_entries[i]
            grids={k:copy.deepcopy(getattr(m,k)) for k in
                   ("goals","holds","radii","dynamic","approach","dock_requested_at")}
            shape={k:copy.deepcopy(getattr(m.envelopes,k)) for k in ("cargo","workspace","station_work","segments","lanes","dock_legs","edge_rates","transit_hulls","loaded_hulls","table_sections","parked_regions","rejected_edges","recovery_entries")}
            # These measured vertices are immutable. Arm motion replaces their record.
            shape["terminal_shapes"]=m.envelopes.terminal_shapes.copy()
            if hasattr(env,"initial_egress_cell"): shape["initial_egress_cell"]=env.initial_egress_cell
            if hasattr(env,"initial_egress_rejected"): shape["initial_egress_rejected"]=env.initial_egress_rejected
            self.grid_worker.m.wall_per_sim=getattr(m,"wall_per_sim",1.)
            start=tuple(tuple(p) for p in poses)
            interrupted={i:e for i,e in self.resume_gates.items() if i not in m.holds}
            failed_reentries=self.failed_reentries.copy()
            def search():
                worker=self.grid_worker
                for key,value in grids.items(): setattr(worker.m,key,value)
                for key,value in shape.items(): setattr(worker.m.envelopes,key,value)
                worker.plan=None
                worker.resume_gates=interrupted
                worker.failed_reentries=failed_reentries
                worker.temp_holds={}
                worker.resource_wait={}
                worker.wait_geometry={}
                tic=time.perf_counter()
                worker.m.search_cancelled=lambda: self.revision!=signature[0]
                try: worker.make_plan(now,start)
                except CancelledError: pass
                return time.perf_counter()-tic
            self.pending=(self.pool.submit(search),signature,start,now)
            self.states=["WORKSPACE_RESERVED" if i in m.holds else "PLANNING" for i in range(2)]
            return False
        future,previous,start,requested=self.pending
        if not future.done(): return False
        duration=future.result()
        self.pending=None
        valid=(previous==signature and all(math.dist(p[:2],q[:2])<.035 and
            abs(math.remainder(p[2]-q[2],2*math.pi))<.07 for p,q in zip(poses,start)))
        worker=self.grid_worker
        admitted=[]
        if valid and worker.plan:
            for i,(a,b,_,_) in self.pending_entries.items():
                route=worker.plan[i]
                if i in worker.temp_holds or len(set(route))==1: continue
                source=m.envelopes.recovery_source(i,poses[i],a,b)
                following=next(p for p in route if p!=route[0])
                end=m.snap(*following[:2],math.degrees(following[2]))
                if (source is None or m.grid_pose(source)!=route[0] or
                        not m.envelopes.entry_certified(i,poses[i],poses[1-i],source,end)):
                    valid=False
                    break
                admitted.append(dict(robot=i,measured_pose=poses[i],cell=source,first_edge=[source,end],
                                     previous_booking=[a,b]))
        self.plan_timings.append(dict(request_s=requested,return_s=now,wall_s=duration,accepted=valid))
        if not valid: return False
        worker=self.grid_worker
        if not worker.plan:
            self.stop(now,worker.states[0],getattr(worker,"last_stop_actor",None))
            self.states=worker.states.copy()
            self.wait_geometry=worker.wait_geometry.copy()
            self.resource_wait={i:(now,reason) for i,(_,reason) in worker.resource_wait.items()}
            return True
        shift=now-requested
        self.plan=worker.plan
        self.requested_goals=tuple(m.goals)
        self.resume_gates={i:edge for i,edge in worker.resume_gates.items() if i in worker.temp_holds}
        self.times=worker.times+shift
        self.durations=worker.durations
        self.slot=0
        self.epoch=worker.epoch+shift
        self.dock_adjustments.clear()
        for i,(a,b) in worker.resume_gates.items():
            if i not in worker.temp_holds and a[:2]==b[:2] and self.plan[i][:2]==[a,b]:
                # The axle is already on this certified pivot. Keep closing the
                # original yaw error instead of backing out for a second turn.
                follower=self.followers[i]
                follower.key=(self.epoch,0)
                follower.phase="rotate"
                follower.turn_sample=tuple(poses[i])
                follower.measured_pivot=m.envelopes.turn_axle(i)
                follower.initial=poses[i][2]
        self.temp_holds=worker.temp_holds.copy()
        self.wait_geometry=worker.wait_geometry.copy()
        self.resource_wait={i:(now,reason) for i,(_,reason) in worker.resource_wait.items()}
        self.history.append(dict(worker.history[-1],times=self.times.tolist(),epoch=self.epoch))
        if admitted:
            self.history[-1]["measured_entries"]=admitted
        self.states=worker.states.copy()
        self.event(now,f"PLAN_ACCEPTED wall={duration:.3f}s")
        return True

    def record_follow_wait(self,now,waiting):
        for i,active in enumerate(waiting):
            since=self.follow_wait[i]
            if active and since is None:
                self.follow_wait[i]=now
                if self.plan and getattr(self.m,"envelopes",None):
                    def segment(k,offset):
                        path=self.plan[k]
                        idx=self.slot+offset
                        return path[min(idx,len(path)-1)],path[min(idx+1,len(path)-1)]
                    pair=[segment(k,int(k==i)) for k in range(2)]
                    self.wait_edges.append(dict(agent=NAMES[i],peer=NAMES[1-i],start=now,epoch=self.epoch,
                        slot=self.slot,reserved_until=float(self.times[min(self.slot+1,len(self.times)-1)]),
                        poses=self.current_poses,edges=pair,sweeps_intersect=self.m.envelopes.clash(pair),
                        cargo=list(self.m.envelopes.cargo)))
            elif not active and since is not None:
                self.wait_intervals.append(dict(robot=NAMES[i],start=since,end=now,duration_s=now-since,
                                                reason="공동 주행 시간표에서 상대의 예약 구간 통과 확인"))
                self.wait_seconds[i]+=now-since
                self.follow_wait[i]=None

    def stop(self,now,reason,actor=None):
        self.last_stop_actor=actor
        self.revision+=1
        if (self.plan and actor is not None and self.history and
                reason in ("DOCK_REENTRY_REQUIRED","FORWARD_EDGE_REPLAN","DRIVE_STALLED")):
            for attempt in self.history[-1].get("dock_reentries",()):
                if attempt["robot"]!=actor: continue
                key=actor,self.m.envelopes.cargo[actor],tuple(attempt["goal"])
                route=tuple(map(tuple,attempt["route"]))
                self.failed_reentries[key]=self.failed_reentries.get(key,frozenset())|{route}
        if self.retained:
            self.retained[0].cancel()
            self.retained=None
        if self.m.case.get("packing") and self.current_poses and reason in ("TRACK_DEVIATION","SCHEDULE_DELAY","MISSED_RESERVATION","DRIVE_STALLED","BRAKING_PATH_BLOCKED","OFF_GRID_REJOIN_BLOCKED","TURN_TUBE_EXIT","FORWARD_EDGE_REPLAN"):
            last=self.last_safety_failure
            edge=None
            if self.plan and actor is not None and reason=="FORWARD_EDGE_REPLAN":
                edge=(actor,tuple(self.plan[actor][self.slot:self.slot+2]))
            repeat=(last and last[0]==reason and last[1]==tuple(self.m.goals) and
                    last[4]==edge and
                    all(math.dist(a[:2],b[:2])<.06 and abs(math.remainder(a[2]-b[2],2*math.pi))<.12
                        for a,b in zip(last[2],self.current_poses)))
            count=last[3]+1 if repeat else 1
            self.last_safety_failure=(reason,tuple(self.m.goals),self.current_poses,count,edge)
            if count>=3:
                self.persistent_block=reason
                self.blocked_actor=actor
        if self.plan and self.m.case.get("packing") and self.current_poses:
            from dock_curve import curved
            for i,path in enumerate(self.plan):
                if i in self.temp_holds and i not in self.m.holds and i in self.resume_gates:
                    # This unfinished curve remained stationary while the peer passed.
                    # Retain its real geometry for the next planning revision.
                    continue
                self.resume_gates.pop(i,None)
                if i in self.m.holds or self.slot+1>=len(path): continue
                a,b=path[self.slot:self.slot+2]
                pose=self.current_poses[i]
                env=self.m.envelopes
                if (env.cell_grid and i==actor and reason=="FORWARD_EDGE_REPLAN"
                        and self.last_safety_failure[3]>=2 and a[:2]!=b[:2]):
                    start,end=(self.m.snap(*p[:2],math.degrees(p[2])) for p in (a,b))
                    source=env.recovery_source(i,pose,a,b)
                    entries=env.alternate_entries(i,pose,self.current_poses[1-i],source,end if source==start else None) if source is not None else ()
                    if entries:
                        env.rejected_edges|={(i,env.cargo[i],start,end)}
                        env.recovery_entries[i]=(source,entries,tuple(pose))
                        self.pending_entries[i]=(a,b,self.m.goals[i],env.cargo[i])
                        if self.persistent_block==reason and self.blocked_actor==i:
                            self.persistent_block=None
                        self.event(now,f"GRID_EDGE_REJECTED {NAMES[i]} {start} -> {end}; measured cell {source} alternatives {sorted(entries)}")
                        continue
                if env.cell_grid:
                    from forward_drive import DockShift
                    if isinstance(env.forward_segment(i,a,b),DockShift):
                        # A docking berth exit can be interrupted while the peer
                        # finishes picking. Keep the entire certified maneuver.
                        self.resume_gates[i]=(tuple(a),tuple(b))
                        continue
                if env.cell_grid and i==actor and reason=="FORWARD_EDGE_REPLAN" and a[:2]==b[:2] and a[2]!=b[2]:
                    start,end=(self.m.snap(*n[:2],math.degrees(n[2])) for n in (a,b))
                    clock=self.edge_clock.get(i)
                    if clock is not None and clock[1] is not None and now>clock[1]:
                        # Charge the observed abandoned motion in addition to the
                        # next nominal quarter turn. This is a time estimate only.
                        nominal=env.edge_model(i,a,b)[1]
                        env.observe_edge(i,a,b,now-clock[1]+nominal)
                    env.rejected_edges |= {(i,env.cargo[i],start,end)}
                    self.event(now,f"GRID_TURN_REJECTED {NAMES[i]} {start} -> {end}")
                    continue
                # A stopped skid base may lie between two grid centres on a
                # booked straight. Keep the edge; trim it to the braked pose
                # when acquiring the next revision, after wheel feedback settles.
                straight=(a[:2]!=b[:2] and abs(math.remainder(a[2]-b[2],2*math.pi))<1e-6
                          and point_segment(pose,a,b)<.035
                          and abs(math.remainder(pose[2]-a[2],2*math.pi))<.11)
                radius=self.m.envelopes.rotation_pivots[i]
                axle=(a[0]-radius*math.cos(pose[2]),a[1]-radius*math.sin(pose[2]))
                turn=math.remainder(b[2]-a[2],2*math.pi)
                progress=math.remainder(pose[2]-a[2],2*math.pi)
                pivot=(a[:2]==b[:2] and
                       .5<abs(math.remainder(b[2]-a[2],2*math.pi))<2. and
                       abs(math.remainder(pose[2]-a[2],2*math.pi))>.07 and
                       0. < progress/turn < 1.08 and point_segment(pose,a,axle)<self.m.cfg["tracking_margin_m"])
                if (pivot or (straight or curved(a,b)) and math.dist(a[:2],pose[:2])>.018) and (
                    math.dist(b[:2],pose[:2])>.020 or abs(math.remainder(b[2]-pose[2],2*math.pi))>.10):
                    self.resume_gates[i]=(tuple(a),tuple(b))
        self.record_follow_wait(now,[False,False])
        if self.plan or self.states[0]!=reason:
            self.event(now,reason)
        if self.plan and not reason.startswith("TASK_"):
            self.replans+=1
        for i,(begin,wait_reason) in self.resource_wait.items():
            self.wait_seconds[i]+=max(0.,now-begin)
            self.wait_intervals.append(dict(robot=NAMES[i],start=begin,end=now,duration_s=max(0.,now-begin),reason=wait_reason,geometry=self.wait_geometry.get(i)))
        self.resource_wait={}
        self.wait_geometry={}
        self.temp_holds={}
        self.record_wait(now,[None,None])
        self.plan=None
        self.progress=[None,None]
        self.states=[reason]*2
        self.arrival=[None,None]
        self.retry_at=now+.65
        self.attempted=None
        return ZERO

    def reset(self,now):
        self.obs=Observations(self.m)
        self.m.dynamic=set()
        self.m.approach.clear()
        self.scan_stamps=None
        self.last=None
        return self.stop(now,"CLOCK_RESET")

    def approach_prefix(self, now, starts, order):
        """Reserve a prefix of the same CBS root path when the two terminal holds conflict."""
        m=self.m
        roots=[]
        for i,start in enumerate(starts):
            # A temporary arm sweep can close the last few cells. Generate a
            # proposal without that lease, then authorize only its clear prefix.
            region=m.envelopes.station_work
            try:
                m.envelopes.station_work=None
                from initial_approach import prepared_suffix
                route=prepared_suffix(m,i,start) or low_level(m,i,start,())
            except SearchLimit:
                route=None
                self.wait_geometry[i]=dict(kind="search_budget",start=start,goal=m.goals[i],peer=None)
            finally:
                m.envelopes.station_work=region
            if not route:
                self.wait_geometry.setdefault(i,dict(kind="independent_no_route",start=start,goal=m.goals[i],peer=None))
                return None
            for j,(a,b) in enumerate(zip(route,route[1:])):
                if not m.packing_step(i,a,b):
                    route=route[:j+1]
                    break
            roots.append(route)
        for wait in order:
            peer=1-wait
            if len(roots[peer])<2: continue
            # Try the furthest interim stop first. The physical docking tolerance
            # is reserved at BOTH endpoints of every candidate, even interim ones.
            for end in range(len(roots[wait])-1,0,-1):
                stop=roots[wait][end]
                if stop==starts[wait]: continue
                pair=roots.copy()
                pair[wait]=roots[wait][:end+1]
                goal=m.goals
                try:
                    m.goals=[path[-1] for path in pair]
                    if m.envelopes.grid_clash([(q,q) for q in m.goals]): continue
                    timed=pair if first_conflict(m,pair) is None else reserve_grid_paths(m,pair)
                    if timed and first_conflict(m,timed) is None:
                        checked,_=cbs(m,starts,validated_seed=timed)
                        if checked:
                            self.event(now,f"CBS_APPROACH_PREFIX {NAMES[wait]} {stop}")
                            return checked
                finally:
                    m.goals=goal
        return None

    def approach_held_peer(self,now,starts):
        """Grant a verified approach while a stationary arm owns the final dock."""
        m=self.m
        held,=m.holds
        moving=1-held
        holds=m.holds
        region=m.envelopes.station_work
        goals=m.goals
        try:
            m.holds={}
            m.envelopes.station_work=None
            try:
                from initial_approach import prepared_suffix
                proposed=prepared_suffix(m,moving,starts[moving]) or low_level(m,moving,starts[moving],())
            except SearchLimit:
                self.wait_geometry[moving]=dict(kind="search_budget",start=starts[moving],goal=goals[moving],peer=None)
                return None
        finally:
            m.holds=holds
            m.envelopes.station_work=region
        if not proposed:
            self.wait_geometry[moving]=dict(kind="independent_no_route",start=starts[moving],goal=goals[moving],peer=None)
            return None
        peer=(starts[held],starts[held])
        def pair(edge):
            return [peer,edge] if held==0 else [edge,peer]
        end=0
        for a,b in zip(proposed,proposed[1:]):
            grid_edges=pair((a,b))
            cartesian=[(holds[held],holds[held]) if i==held else
                       tuple(m.grid_pose(q) for q in e) for i,e in enumerate(grid_edges)]
            static=m.packing_step(moving,a,b)
            conflict=m.envelopes.grid_clash(grid_edges)
            if not static or conflict:
                ur=not m.envelopes.station_clear(moving,*cartesian[moving],region)
                self.wait_geometry[moving]=dict(kind="held_sweep" if conflict else "arm_sweep" if ur else "observed_obstacle",
                    peer=NAMES[held] if conflict else "ur5e" if ur else None,start=a,goal=b,
                    conflict_edges_map=cartesian,slot=end,bounds_map=(np.asarray(region).tolist() if ur else None))
                break
            end+=1
        try:
            for k in range(end,0,-1):
                interim=proposed[k]
                if interim==starts[moving]: continue
                m.goals=goals.copy()
                m.goals[moving]=interim
                routes=[[s] for s in starts]
                routes[moving]=proposed[:k+1]
                if first_conflict(m,routes) is not None: continue
                checked,_=cbs(m,starts,validated_seed=routes)
                if checked:
                    self.event(now,f"CBS_HELD_APPROACH {NAMES[moving]} {interim}")
                    return checked
        finally:
            m.goals=goals
        return None

    def make_plan(self,now,poses):
        m=self.m
        starts=[m.snap(x,y,math.degrees(h)) for x,y,h in poses]
        resume=self.resume_gates if m.case.get("packing") else {}
        if m.case.get("packing"):
            starts=[s if i in resume else m.envelopes.rejoin_cell(i,p,s) for i,(p,s) in enumerate(zip(poses,starts))]
            if any(s is None for s in starts):
                return self.stop(now,"BLOCKED_SHUTTLE_REJOIN")
        if m.case.get("packing"):
            # A skid base interrupted part-way through a turn can stop between
            # cardinal headings. Reserve the entire quarter turn at its nearest
            # grid vertex before allowing the follower to finish the rotation.
            for i,(pose,cell) in enumerate(zip(poses,starts)):
                if i in m.holds or i in resume: continue
                xy=m.xy(cell)
                dist=math.dist(pose[:2],xy)
                yaw=m.angle(cell[2])
                remaining=math.remainder(yaw-pose[2],2*math.pi)
                if abs(remaining)<=.14 or dist>m.grid/math.sqrt(2)+1e-8: continue
                turn=math.copysign(math.pi/2,remaining)
                prev=(cell[0],cell[1],(cell[2]-int(math.copysign(1,remaining)))%4)
                edge=((*xy,m.angle(prev[2])),(*xy,yaw))
                other=poses[1-i]
                pair=[edge,(other,other)] if i==0 else [(other,other),edge]
                env=m.envelopes
                if env.cell_grid:
                    # Both ends of the interrupted quarter are cardinal headings.
                    # The nearer one may have a rejected turn or an occupied
                    # sweep. Lease a whole quarter before resuming any yaw.
                    for a,b in ((prev,cell),(cell,prev)):
                        candidate=(m.grid_pose(a),m.grid_pose(b))
                        leased=[candidate,(other,other)] if i==0 else [(other,other),candidate]
                        if env.step(i,a,b) and not env.clash(leased,tracking=dist):
                            resume[i]=candidate
                            break
                    continue
                if (env.clash(pair,tracking=dist) or not env.observed_clear(i,*edge)
                        or not env.sweep(i,prev,cell,env.cargo[i])): continue
                if all(env.valid(i,xy[0]-r*math.cos(h),xy[1]-r*math.sin(h),h,
                                 .055+dist,env.cargo[i],refine_pixels=True)
                       for h in np.linspace(yaw-turn,yaw,33)
                       for r in (0.,env.rotation_pivots[i]/2,env.rotation_pivots[i])):
                    resume[i]=edge
        if resume:
            for i,(a,b) in list(resume.items()):
                if a[:2]==b[:2] or abs(math.remainder(b[2]-a[2],2*math.pi))>1e-6: continue
                # A waypoint behind the rear of the actual chassis no longer
                # grants a lease. Book the containing edge and stopped peer.
                begin=m.snap(*a[:2],math.degrees(a[2]))
                finish=m.snap(*b[:2],math.degrees(b[2]))
                count=abs(finish[0]-begin[0])+abs(finish[1]-begin[1])
                if count==0 or begin[0]!=finish[0] and begin[1]!=finish[1]: continue
                dx,dy=(finish[0]-begin[0])//count,(finish[1]-begin[1])//count
                along=np.dot(np.subtract(poses[i][:2],a[:2]),np.subtract(b[:2],a[:2]))/(count*m.grid**2)
                index=max(0,min(count-1,math.floor(along)))
                edge=[(*m.xy((begin[0]+k*dx,begin[1]+k*dy,begin[2])),a[2]) for k in (index,index+1)]
                if point_segment(poses[i],*edge)<.035:
                    resume[i]=tuple(edge)
            for i,(a,b) in resume.items():
                starts[i]=m.snap(*b[:2],math.degrees(b[2]))
            swept=[resume.get(i,(p,p)) for i,p in enumerate(poses)]
            peer_conflict=m.envelopes.clash(swept)
            for i,(a,b) in resume.items():
                source=m.snap(*a[:2],math.degrees(a[2]))
                observation=m.envelopes.observed_clear(i,a,b)
                static=m.envelopes.sweep(i,source,starts[i],m.envelopes.cargo[i])
                if peer_conflict or not observation or not static:
                    answer=self.stop(now,"INTERRUPTED_DOCK_SWEEP_BLOCKED",i)
                    self.wait_geometry[i]=dict(kind="interrupted_sweep",peer=NAMES[1-i] if peer_conflict else None,
                        start=source,goal=starts[i],edges_map=swept,peer_overlap=peer_conflict,
                        observations_clear=observation,static_clear=static)
                    return answer
        anchors=[tuple(p[:2]) if i in m.holds or i in resume else m.xy(s) for i,(p,s) in enumerate(zip(poses,starts))]
        edges=[(p[:2],a) for p,a in zip(poses,anchors)]
        overlap=(m.envelopes.clash([(p,(*a,p[2])) for p,a in zip(poses,anchors)]) if hasattr(m,"envelopes") else
                 separation(*edges[0],*edges[1])<=sum(m.radii))
        if overlap or any(
                not m.clear_for(i,a,b) or hasattr(m,"envelopes") and not m.envelopes.observed_clear(i,poses[i],(*b,m.angle(starts[i][2])))
                for i,(a,b) in enumerate(edges)):
            return self.stop(now,"BLOCKED_REJOIN")
        m.dock_reentries={}
        if getattr(getattr(m,"envelopes",None),"cell_grid",False):
            from dock_reentry import reached
            for i,(s,p) in enumerate(zip(starts,poses)):
                if i in m.holds or i in resume or s!=m.goals[i] or reached(m,p,s,i): continue
                key=i,m.envelopes.cargo[i],s
                m.dock_reentries[i]=(s,p,self.failed_reentries.get(key,frozenset()))
        m.start_requires_translation=set()
        if getattr(getattr(m,"envelopes",None),"full_navigation",False):
            # Use the same longitudinal pivot-entry tolerance as the follower.
            # A measured start near the end of its cell must first take a
            # booked translation. Waiting in that cell cannot improve its pose.
            for i,(p,s) in enumerate(zip(poses,starts)):
                if i in resume or i in m.holds: continue
                x,y,yaw=m.grid_pose(s)
                along=(p[0]-x)*math.cos(yaw)+(p[1]-y)*math.sin(yaw)
                if abs(along)>=m.grid/8:
                    m.start_requires_translation.add(i)
        paths=None
        # A terminal footprint is reserved indefinitely. When the requested endpoints
        # overlap, increasing the joint search horizon cannot make both admissible.
        overlap_docks=(m.case.get("packing") and not m.holds and
                       m.envelopes.grid_clash([(g,g) for g in m.goals]))
        # starts[] already represents the certified end of each interrupted
        # curve. Validate cached suffixes there and prepend the still-reserved
        # physical connector below before dispatching either client.
        if m.case.get("packing") and not m.holds and not overlap_docks:
            from initial_approach import validated
            paths=validated(m,starts)
        if paths is None and m.case.get("packing") and not resume and not overlap_docks:
            from initial_approach import recent_routes
            paths=recent_routes(m,starts)
        replay_index=None
        if m.case.get("packing") and not resume and not overlap_docks:
            from initial_approach import replay_candidate
            original=replay_candidate(m,starts)
            if original is not None:
                replay_index,paths=original
        def joint_plan(candidate):
            return cbs(m,starts,validated_seed=candidate)

        bounded=m.case.get("packing") and not m.holds
        if bounded: m.search_deadline=time.monotonic()+7.
        try:
            if overlap_docks:
                nodes=0
                self.event(now,"TERMINAL_SWEEPS_OVERLAP")
            else: paths,nodes=joint_plan(paths)
        except SearchLimit as exc:
            paths=None
            if not bounded: return self.stop(now,"SEARCH_LIMIT "+str(exc))
            self.event(now,"공동 경로 탐색 한도 · 정차한 상대를 예약하고 개별 경로 검사")
        finally:
            if bounded: m.search_deadline=None
        if paths is None and len(m.holds)==1 and m.case.get("packing"):
            paths=self.approach_held_peer(now,starts)
            if paths: nodes=1
        if paths is None and m.run:
            # A moving job can temporarily target a dock which the peer still needs
            # for a different phase. Test both joint plans with one stationary peer.
            phases=getattr(m,"job_phases",[])
            if not m.holds and (phases or m.case.get("packing")):
                if overlap_docks:
                    # The east table1 docks physically overlap. Give the earlier request priority,
                    # with the peer's measured stationary footprint reserved for the whole approach.
                    # Grant the shared approach to the earlier predicted arrival. Both requests
                    # survive this reservation and the other owner resumes after release.
                    def arrival_estimate(i):
                        distance=math.dist(poses[i][:2],m.xy(m.goals[i]))
                        return (distance/m.geometry[i]["linear_limit_m_s"],m.dock_requested_at[i],i)
                    wait_order=sorted(range(2),key=arrival_estimate,reverse=True)
                elif phases:
                    wait_order=sorted(range(2),key=lambda i:phases[i]!="DELIVERY")
                else:
                    # One unreachable goal must not suppress a collision-free trip by the peer.
                    wait_order=sorted(range(2),key=lambda i:(m.dock_requested_at[i],i),reverse=True)
                if getattr(m,"cardinal_cbs",False):
                    m.search_deadline=time.monotonic()+12.
                    try:
                        paths=self.approach_prefix(now,starts,wait_order)
                        if paths: nodes=1
                    except SearchLimit:
                        pass
                    finally:
                        m.search_deadline=None
                if paths is None and overlap_docks and not self.wait_geometry and m.goals[1]==m.snap(*m.docks[1]["jackal_direct"]):
                    # Reserve parallel progress down the aisle up to the straight north approach.
                    # Only the final shared table workspace waits for the other owner's release.
                    requested=m.goals
                    m.goals=[requested[0],m.snap(*m.docks[1]["jackal_predock"])]
                    m.search_deadline=time.monotonic()+2.
                    try:
                        # A Jackal already at the staging dock can hold that cell while
                        # the Husky finishes its approach under the same joint checks.
                        if starts!=m.goals:
                            from initial_approach import validated
                            paths=validated(m,starts)
                            paths,nodes=joint_plan(paths)
                    except SearchLimit:
                        paths=None
                    finally:
                        m.search_deadline=None
                        m.goals=requested
                    if paths: self.event(now,"RESERVE_SHORT_FACE_APPROACH")
                if (paths is None and overlap_docks and
                    m.goals==[m.snap(*m.docks[i][name]) for i,name in enumerate(("husky_final","jackal_final"))]):
                    # The full cartons overlap only at the two unloading endpoints. Let the
                    # later arrival travel as far as its collision-free approach to table3.
                    from initial_approach import recent_routes
                    requested=m.goals.copy()
                    # Both full envelopes need the same terminal clearance. Test staging the
                    # later requester first; either agent may continue on a certified path.
                    stage_order=sorted(range(2),key=lambda i:(m.dock_requested_at[i],i),reverse=True)
                    try:
                        for wait in stage_order:
                            staging=m.snap(*m.docks[wait][("husky_finished","jackal_finished")[wait]])
                            if staging==starts[wait]: continue
                            m.goals=requested.copy()
                            m.goals[wait]=staging
                            m.search_deadline=time.monotonic()+6.
                            try:
                                paths=recent_routes(m,starts)
                                paths,nodes=joint_plan(paths)
                            except SearchLimit: paths=None
                            if paths:
                                self.event(now,"RESERVE_TABLE3_APPROACH "+NAMES[wait])
                                break
                    finally:
                        m.search_deadline=None
                        m.goals=requested
                # Prefer completing an already-started, checked dock curve when
                # either agent can safely use the shared station first.
                for wait in sorted(wait_order,key=lambda candidate:candidate in resume):
                    if paths is not None: break
                    actual_goals=m.goals.copy()
                    m.holds[wait]=tuple(poses[wait])
                    m.goals[wait]=starts[wait]
                    try:
                        if m.case.get("packing"): m.search_deadline=time.monotonic()+6.
                        candidate=None
                        if m.case.get("packing"):
                            from initial_approach import recent_routes
                            candidate=recent_routes(m,starts)
                        candidate,nodes=joint_plan(candidate)
                    except SearchLimit:
                        candidate=None
                    finally:
                        m.search_deadline=None
                        m.holds.pop(wait)
                        m.goals=actual_goals
                    # One grid state still requires closed-loop alignment to a metric packing dock.
                    if candidate and (len(candidate[1-wait])>1 or overlap_docks):
                        paths=candidate
                        self.temp_holds={wait:tuple(poses[wait])}
                        detail=self.wait_geometry.setdefault(wait,dict(
                            kind="terminal_overlap" if overlap_docks else "joint_approach",
                            peer=NAMES[1-wait] if overlap_docks else None,
                            start=starts[wait],goal=m.goals[wait],peer_goal=m.goals[1-wait]))
                        reason={"independent_no_route":"상대 예약을 제외해도 목표까지 유효한 격자 경로 없음",
                                "search_budget":"단독 격자 탐색 한도 도달",
                                "terminal_overlap":"두 목표 셀의 최종 정차 외곽 분리 필요",
                                "joint_approach":"현재 출발 자세에서 동시 접근 경로 미확보"}[detail["kind"]]
                        self.resource_wait[wait]=(now,reason)
                        self.event(now,"WAIT_WORKSPACE "+NAMES[wait])
                        break
        if paths is None:
            self.try_parking(poses,starts)
            witnesses=self.wait_geometry.copy()
            result=self.stop(now,"NO_ROUTE_WITHIN_HORIZON")
            self.wait_geometry=witnesses
            if m.case.get("packing") and len(m.holds)==1 and m.envelopes.grid_clash([(g,g) for g in m.goals]):
                waiting=1-next(iter(m.holds))
                self.resource_wait[waiting]=(now,"정차한 상대 로봇의 table1 도크 및 조작 공간 해제")
                self.states[waiting]="WAITING_FOR_WORKSPACE"
            for i,detail in witnesses.items():
                if detail.get("peer"):
                    self.resource_wait[i]=(now,"겹치는 정차 외곽 또는 팔 영역이 해제된 뒤 재계획")
                    self.states[i]="WAITING_FOR_WORKSPACE"
                elif detail["kind"]=="independent_no_route":
                    self.resource_wait[i]=(now,"상대 예약을 제외해도 목표까지 유효한 격자 경로 없음")
                    self.states[i]="NO_ROUTE_WITHIN_HORIZON"
            return result
        if m.case.get("packing") and not resume and not self.temp_holds:
            from initial_approach import recent_routes
            recent_routes(m,starts,save=paths)
        grid_paths=paths
        if getattr(m,"independent_segments",False):
            paths=m.envelopes.independent_segments(paths)
        def wp(s):
            return m.grid_pose(s)
        self.plan=[[tuple(poses[i])] if i in m.holds or i in self.temp_holds else [wp(s) for s in path] for i,path in enumerate(paths)]
        # Both connectors get a reserved slot for turn-drive-turn from the measured stop.
        connector=any(math.dist(p[:2],a)>.065 or abs(math.remainder(p[2]-wp(s)[2],2*math.pi))>.14
                      for i,(p,a,s) in enumerate(zip(poses,anchors,starts)) if i not in m.holds and i not in self.temp_holds)
        self.durations=[]
        for j in range(max(map(len,self.plan))-1):
            budget=2.
            for i,(path,drive) in enumerate(zip(self.plan,m.geometry)):
                a,b=path[min(j,len(path)-1)],path[min(j+1,len(path)-1)]
                if m.case.get("packing") and m.envelopes.cell_grid and math.dist(a[:2],b[:2])>m.grid+1e-6:
                    key,duration=m.envelopes.edge_model(i,a,b)
                    if key[0] not in ("dock_approach","dock_departure"):
                        return self.stop(now,"UNCERTIFIED_DOCK_EDGE",i)
                    budget=max(budget,4.+2.*duration,m.cfg["slot_s"])
                elif m.case.get("packing") and m.envelopes.forward and a[2]!=b[2]:
                    seg=m.envelopes.forward_segment(i,a,b)
                    if seg is None: return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                    duration=abs(seg[0])*max(1/m.turn_speed(i),seg[1]/drive["linear_limit_m_s"])
                    budget=max(budget,4.+2.*duration,m.cfg["slot_s"])
                elif a[2]!=b[2]:
                    budget=max(budget,m.cfg["slot_s"])
                else:
                    # Skid chassis may need to correct measurable cross-track drift after a pivot.
                    settle=16. if m.case.get("packing") else 3.5
                    budget=max(budget,settle+1.65*math.dist(a[:2],b[:2])/drive["linear_limit_m_s"])
            self.durations.append(budget)
        # A fallback CBS branch may have reserved a measured stationary body
        # instead of its future curve endpoint. Its peer may execute that checked
        # route now. Only prepend the interrupted edges that actually have a grant.
        resume={i:segment for i,segment in resume.items() if i not in self.temp_holds}
        if resume and any(i not in resume and i not in m.holds and
                          math.dist(p[:2],self.plan[i][0][:2])>.002 for i,p in enumerate(poses)):
            connector=True
        if connector and m.case.get("packing"):
            for i,(p,anchor) in enumerate(zip(poses,anchors)):
                if i in resume or i in m.holds or i in self.temp_holds: continue
                # Only the currently reserved section may recover an interrupted
                # pivot. A fresh plan cannot cut diagonally to another grid cell.
                if abs(math.remainder(p[2]-wp(starts[i])[2],2*math.pi))>.14 or math.dist(p[:2],anchor)>.035:
                    return self.stop(now,"OFF_GRID_REJOIN_BLOCKED",i)
            connector=False
        if connector:
            budget=4.
            for p,a,drive in zip(poses,anchors,m.geometry):
                dx,dy=a[0]-p[0],a[1]-p[1]
                theta=math.atan2(dy,dx) if math.hypot(dx,dy)>.21 else p[2]
                if abs(math.remainder(theta-p[2],2*math.pi))>math.pi/2:
                    theta+=math.pi
                heading=round(p[2]/(math.pi/2))*math.pi/2
                turns=abs(math.remainder(theta-p[2],2*math.pi))+abs(math.remainder(heading-theta,2*math.pi))
                budget=max(budget,5.+1.5*math.hypot(dx,dy)/drive["linear_limit_m_s"]+
                           turns/(math.pi/2)*m.cfg["slot_s"])
            for i,(p,path) in enumerate(zip(poses,self.plan)):
                path.insert(0,path[0] if i in resume else tuple(p))
            self.durations.insert(0,budget)
        if resume:
            for i,path in enumerate(self.plan):
                if i in resume:
                    a,b=resume[i]
                    path.insert(0,a)
                else:
                    # The peer owns its measured stationary footprint until the cleared edge ends.
                    path.insert(0,path[0])

            self.durations.insert(0,m.cfg["slot_s"])
        self.epoch=now+.25
        self.times=np.r_[self.epoch,self.epoch+np.cumsum(self.durations)]
        self.slot=0
        self.history.append(dict(epoch=self.epoch,nodes=nodes,times=self.times.tolist(),paths=self.plan,replay_plan_index=replay_index if replay_index is not None and grid_paths==original[1] else None))
        if m.dock_reentries:
            from itertools import groupby
            self.history[-1]["dock_reentries"]=[dict(robot=i,goal=goal,pose=pose,
                route=[cell for cell,_ in groupby(grid_paths[i])])
                for i,(goal,pose,_) in m.dock_reentries.items()
                if i not in self.temp_holds and len(set(grid_paths[i]))>1 and grid_paths[i][-1]==goal]
        if getattr(getattr(m,"envelopes",None),"cell_grid",False):
            from route_contract import record_route_geometry
            record_route_geometry(self.history[-1],m.envelopes)
        if getattr(m,"independent_segments",False):
            pivots=[]
            for i,path in enumerate(grid_paths):
                for a,b in zip(path,path[1:]):
                    pa,pb=wp(a),wp(b)
                    if m.envelopes.forward:
                        segment=m.envelopes.forward_segment(i,pa,pb)
                        if segment is None: raise ValueError("CBS 예약 간선에 해당하는 구동 동작 없음")
                        if segment[0]:
                            pivots.append(dict(robot=i,grid=[a,b],map_ends=[pa,pb],
                                direction=1 if segment[0]>0 else -1,angle_rad=segment[0],
                                axle_m=m.envelopes.drive_axle(i,segment[0]),radius_m=segment[1],
                                tracking_box_m=m.envelopes.authorized_padding(i,segment,pa,pb,m.envelopes.cargo[i])))
                        continue
                    offset=m.envelopes.offset_pivot(i,pa,pb)
                    if offset:
                        anchor,_,_,angle=offset
                        direction=1 if angle>0 else -1
                        if not m.envelopes.offset_clear(i,pa,pb,m.envelopes.cargo[i]):
                            raise ValueError("회전 후 직선 정렬의 예약 형상 오류")
                    elif a[:2]==b[:2] and (b[2]-a[2])%4==2:
                        anchor=m.xy(a)
                        direction=m.envelopes.turnaround(i,*anchor,pa[2],m.envelopes.cargo[i])
                    else:
                        continue
                    if not direction: raise ValueError("검증되지 않은 회전 방향")
                    from footprint import PIVOT_TRACK_M,OFFSET_TRACK_M
                    pivots.append(dict(robot=i,cell=a[:2],center=anchor,grid=[a,b],map_ends=[pa,pb],
                        headings=[a[2],b[2]],direction=direction,axle_m=m.envelopes.turn_axle(i),tracking_box_m=OFFSET_TRACK_M if offset else m.envelopes.turn_spec(i,*anchor,pa[2],m.envelopes.cargo[i])[1]))
            self.history[-1]["certified_turns"]=pivots
            if not m.envelopes.cell_grid:
                self.history[-1]["grid_paths"]=grid_paths
            self.history[-1]["grid_reference"]="base_link"
        self.event(now,f"PLAN {len(self.history)} CBS={nodes} slots={len(self.durations)}")
        self.states=["WAITING"]*2

    def try_parking(self,poses,starts):
        # 이 복도 시나리오에는 별도의 공장 주차 임무가 없다.
        return False

    def record_wait(self,now,slots):
        for i,slot in enumerate(slots):
            previous=self.wait_open[i]
            if previous and previous[0]!=slot:
                key,start=previous
                duration=max(0.,now-start)
                self.wait_seconds[i]+=duration
                self.wait_intervals.append(dict(robot=NAMES[i],slot=key[1],start=start,end=now,
                    duration_s=duration,reason="CBS 충돌 구간을 상대 로봇에 예약"))
                self.wait_open[i]=None
            if slot is not None and self.wait_open[i] is None:
                self.wait_open[i]=slot,now

    def dock_clearance_command(self,now,poses,commands,continuing=False):
        """Certify a short straight correction when scaling a dock turn cannot clear a wall."""
        from dock_curve import curved,trace
        m=self.m
        if getattr(m.envelopes,"forward",None): return None
        for i,(path,pose) in enumerate(zip(self.plan,poses)):
            if self.slot+1>=len(path) or i in m.holds or i in self.temp_holds: continue
            a,b=path[self.slot:self.slot+2]
            if not curved(a,b): continue
            cargo=m.envelopes.cargo[i]
            other=1-i
            peer_path=self.plan[other]
            peer=(poses[other],poses[other]) if other in m.holds or other in self.temp_holds else (
                peer_path[min(self.slot,len(peer_path)-1)],peer_path[min(self.slot+1,len(peer_path)-1)])
            v,w=commands[i]
            nominal=m.envelopes.braking_path(i,pose,.25*v,.25*w)
            curve=trace(tuple(a),tuple(b),m.envelopes.pivots[i])
            key=(i,tuple(a),tuple(b))
            active=self.dock_adjustments.get(key)
            if active is not None:
                origin,direction=active
                remaining=.08-math.dist(origin,pose[:2])
                if remaining<=.008:
                    # The authorized correction has been consumed. Approaching the
                    # dock again must not reactivate this old reverse command.
                    self.dock_adjustments.pop(key)
                    continue
                directions=(direction,)
            else:
                if continuing or all(m.envelopes.valid(i,*p,.032,cargo) for p in nominal): continue
                remaining=.08
                directions=(-1,1)
            for direction in directions:
                speed=direction*.065
                dx,dy=math.cos(pose[2]),math.sin(pose[2])
                distance=max(remaining,.065*(m.cfg["sensor_timeout_s"]+1/15)+.065**2/(2*.22))
                course=[(pose[0]+direction*d*dx,pose[1]+direction*d*dy,pose[2])
                        for d in np.linspace(0.,distance,12)]
                if not all(m.envelopes.valid(i,*q,.032,cargo) and
                           min(math.dist(q[:2],p[:2]) for p in curve)<m.cfg["tracking_margin_m"]-.025
                           for q in course): continue
                if not m.envelopes.observed_clear(i,pose,course[-1]): continue
                pair=[(pose,course[-1]),peer]
                if m.envelopes.clash(pair if i==0 else pair[::-1]): continue
                # Only move if this correction opens clearance for the requested turn.
                if active is None:
                    if not all(m.envelopes.valid(i,*p,.040,cargo)
                            for p in m.envelopes.braking_path(i,course[-1],.55*v,.55*w)): continue
                    self.dock_adjustments[key]=(tuple(pose[:2]),direction)
                    self.event(now,"DOCK_CLEARANCE_ADJUST "+NAMES[i])
                self.states[i]="DOCK_CLEARANCE_ADJUST"
                result=list(commands)
                result[i]=(speed,0.)
                safe,_=self.braking_commands(poses,result)
                if safe is not None: return safe
        return None

    def step(self,now,poses,scans):
        self.current_poses=poses
        cmd=self._step(now,poses,scans)
        slots=[None,None]
        if self.plan and now>=self.epoch:
            for i,path in enumerate(self.plan):
                if i not in self.resource_wait and i not in self.m.holds and self.slot+1<len(path) and path[self.slot]==path[self.slot+1]:
                    slots[i]=(self.epoch,self.slot)
        self.record_wait(now,slots)
        return cmd

    def braking_commands(self,poses,commands):
        """Select the fastest jointly safe pair without coupling both speed scales."""
        m=self.m
        active=[abs(v)+abs(w)>.005 for v,w in commands]
        levels=[(1.,.55,.25) if a else (1.,) for a in active]
        # On equal total progress, share clearance; the oldest dock request
        # breaks the remaining tie. This ranks control actions, not goals.
        first=min(range(2),key=lambda i:m.dock_requested_at[i])
        pairs=sorted(((a,b) for a in levels[0] for b in levels[1]),
                     key=lambda p:(sum(p),min(p),p[first]),reverse=True)
        booked=[m.envelopes.forward_segment(i,*route[self.slot:self.slot+2])
                if route and self.slot+1<len(route) and m.envelopes.forward else None
                for i,route in enumerate(self.plan or ((),()))]
        paths={}
        def path(i,factor):
            key=i,factor
            if key not in paths:
                v,w=commands[i]
                sweep=m.envelopes.braking_path(i,poses[i],v*factor,w*factor,booked[i])
                if active[i] and not all(m.envelopes.valid(i,*p,.032,m.envelopes.cargo[i],refine_pixels=True)
                                        and m.envelopes.observed_clear(i,p,p) for p in sweep):
                    sweep=None
                paths[key]=sweep
            return paths[key]
        for factors in pairs:
            left,right=(path(i,f) for i,f in enumerate(factors))
            if left is None or right is None: continue
            if any(m.envelopes.pose_clash(pair,braking_from=(left[max(0,j-1)],right[max(0,j-1)]))
                   for j,pair in enumerate(zip(left,right))): continue
            for i,f in enumerate(factors):
                if f<1.: self.states[i]="BRAKING_CLEARANCE"
            return [(v*f,w*f) for (v,w),f in zip(commands,factors)],None
        blocked=next((i for i in range(2) if active[i] and all(path(i,f) is None for f in levels[i])),None)
        if blocked is None and active.count(True)==1: blocked=active.index(True)
        return None,blocked

    def _step(self,now,poses,scans):
        m=self.m
        if self.last is not None and (now<self.last-.00001 or now-self.last>.6):
            self.reset(now)
        self.last=now
        if poses is None or scans is None or any(s is None or not -.005<=now-s[0]<m.cfg["sensor_timeout_s"]
                                                  for s in scans):
            return self.stop(now,"STALE_SCAN_OR_TF")
        for s,spec in zip(scans,m.specs):
            ranges=s[3]
            if len(ranges)!=spec["scan"]["intervals"]+1 or not np.any(np.asarray(ranges)>=spec["scan"]["min_m"]):
                return self.stop(now,"INVALID_SCAN")
        if not all(math.isfinite(v) for p in poses for v in p):
            return self.stop(now,"INVALID_POSE")
        if (m.envelopes.pose_clash(poses) if hasattr(m,"envelopes") else
                math.dist(poses[0][:2],poses[1][:2])<=sum(m.body)+.08):
            return self.stop(now,"SEPARATION_STOP")
        stamps=tuple(s[0] for s in scans)
        if stamps!=self.scan_stamps:
            self.update_scans(now,scans,poses)
            self.scan_stamps=stamps
        if self.plan is None:
            key=(frozenset(m.dynamic),tuple((round(p[0],1),round(p[1],1),round(p[2],1)) for p in poses))
            if m.case.get("packing"):
                key+=(self.workspace_key(),tuple(m.goals),tuple(m.holds),tuple(m.envelopes.cargo))
            if now>=self.retry_at and (self.pending is not None or key!=self.attempted):
                if m.case.get("packing"):
                    if self.plan_packing(now,poses): self.attempted=key
                else:
                    self.make_plan(now,poses)
                    self.attempted=key
            return ZERO
        if self.retained and getattr(m,"advance_disjoint",False) and now>=self.epoch:
            from retained_route import join
            join(self,now,poses,early=True)
        if self.temp_holds and not self.retained and now>=self.epoch and getattr(m,"advance_disjoint",False):
            from retained_route import finish_interrupted,resume_hint
            stamp=(id(self.plan),self.epoch,self.slot,frozenset(m.dynamic))
            if stamp!=getattr(self,"checked_interrupted_hold",None):
                self.checked_interrupted_hold=stamp
                if not finish_interrupted(self,now,poses):
                    resume_hint(self,now,poses)
        # Check the remainder of each reserved path, including indefinite goal holds.
        for i,path in enumerate(self.plan):
            held=m.holds.get(i,self.temp_holds.get(i))
            if held is not None:
                if math.dist(poses[i][:2],held[:2])>.05 or abs(math.remainder(poses[i][2]-held[2],2*math.pi))>.10:
                    return self.stop(now,"STATIONARY_POSE_DRIFT")
                continue
            prev=path[min(self.slot,len(path)-1)]
            for offset,q in enumerate(path[min(self.slot+1,len(path)-1):]):
                if (offset==0 and m.case.get("packing") and
                        not m.envelopes.station_clear(i,prev,q,m.envelopes.station_work)):
                    from retained_route import retain
                    region=np.asarray(m.envelopes.station_work).tolist()
                    detail=dict(kind="arm_sweep",peer="ur5e",bounds_map=region,edge=[prev,q],
                                slot=self.slot,scheduled_until_s=float(self.times[min(self.slot+1,len(self.times)-1)]))
                    if retain(self,now,poses,i):
                        self.wait_geometry[i]=detail
                        self.resource_wait[i]=(now,"UR5e 퇴각 후 같은 격자 간선 재검사")
                        break
                    result=self.stop(now,"ARM_SWEEP_CONFLICT",i)
                    self.wait_geometry[i]=detail
                    self.resource_wait[i]=(now,"UR5e 작업 외곽과 겹친 간선 재계획")
                    return result
                if (not m.clear_for(i,prev[:2],q[:2]) or hasattr(m,"envelopes") and
                    (not m.envelopes.observed_clear(i,prev,q,check_station=False) or not m.envelopes.observed_clear(i,poses[i],poses[i]))):
                    return self.stop(now,"OBSERVED_BLOCKAGE")
                prev=q
        if now<self.epoch:
            return ZERO
        commands=[]
        reached=[]
        for i,(p,path) in enumerate(zip(poses,self.plan)):
            if i in m.holds or i in self.temp_holds:
                reached.append(True)
                commands.append((0.,0.))
                self.states[i]="WAITING_FOR_WORKSPACE" if i in self.temp_holds else "WORKSPACE_RESERVED"
                continue
            a=path[min(self.slot,len(path)-1)]
            q=path[min(self.slot+1,len(path)-1)]
            terminal_cell=(getattr(getattr(m,"envelopes",None),"cell_grid",False)
                           and self.slot+1>=len(path)-1 and q==m.grid_pose(m.goals[i]))
            if terminal_cell:
                from dock_reentry import reached as dock_reached
                if a==q and not dock_reached(m,p,m.goals[i],i):
                    return self.stop(now,"DOCK_REENTRY_REQUIRED",i)
            edge_key=(self.epoch,self.slot,a,q)
            if m.case.get("packing") and self.edge_clock.get(i,(None,))[0]!=edge_key:
                # Interrupted curves may resume midway. Only time complete edges.
                at_start=(math.dist(p[:2],a[:2])<=m.cfg["tracking_margin_m"] and
                          abs(math.remainder(p[2]-a[2],2*math.pi))<=.12 and
                          (a[:2]==q[:2] or math.dist(p[:2],a[:2])<math.dist(p[:2],q[:2])))
                self.edge_clock[i]=(edge_key,now if at_start else None)
            previous_settle=self.settled_edges.get(i)
            if (m.case.get("packing") and a==q and self.slot+1<len(path)-1 and previous_settle
                    and previous_settle[0]==(self.epoch,self.slot-1)):
                other=self.plan[1-i]
                other_edge=(other[min(self.slot,len(other)-1)],other[min(self.slot+1,len(other)-1)])
                hold=(p,p)
                if (math.dist(p[:2],previous_settle[1][:2])<=.045 and
                        abs(math.remainder(p[2]-previous_settle[1][2],2*math.pi))<=.12 and
                        not m.envelopes.clash([hold,other_edge] if i==0 else [other_edge,hold]) and
                        m.envelopes.observed_clear(i,*hold)):
                    self.settled_edges[i]=((self.epoch,self.slot),tuple(p))
            settled=self.settled_pose(i) if m.case.get("packing") else None
            if settled is not None:
                if terminal_cell and not dock_reached(m,p,m.goals[i],i):
                    return self.stop(now,"DOCK_REENTRY_REQUIRED",i)
                if math.dist(p[:2],settled[:2])>.045 or abs(math.remainder(p[2]-settled[2],2*math.pi))>.12:
                    return self.stop(now,"STATIONARY_POSE_DRIFT")
                reached.append(True)
                commands.append((0.,0.))
                self.states[i]="ARRIVED" if self.slot+1>=len(path)-1 else "WAITING_RESERVED"
                continue
            pivot=m.cfg["turn_pivot_m"][NAMES[i]]
            # The follower centres the calibrated drive axle. The larger
            # footprint radius independently bounds wheel-load transfer.
            deviation=point_segment(p,a,q)
            if m.case.get("packing"):
                from dock_curve import curved,trace
                from forward_drive import DockShift,samples
                segment=m.envelopes.forward_segment(i,a,q) if m.envelopes.forward else None
                if segment is not None and (segment[0] or isinstance(segment,DockShift)):
                    deviation=min(math.dist(p[:2],v[:2]) for v in samples(tuple(a),tuple(q),m.envelopes.drive_axle(i,segment[0]),segment))
                elif curved(a,q):
                    deviation=min(math.dist(p[:2],node[:2]) for node in trace(tuple(a),tuple(q),m.envelopes.pivots[i]))
                elif offset_turn:=m.envelopes.offset_pivot(i,tuple(a),tuple(q)):
                    anchor=offset_turn[0]
                    radius=m.envelopes.rotation_pivots[i]
                    axle=(anchor[0]-radius*math.cos(p[2]),anchor[1]-radius*math.sin(p[2]))
                    deviation=point_segment(p,anchor,axle)
                elif a[:2]==q[:2] and a[2]!=q[2]:
                    center=(a[0]-pivot*math.cos(p[2]),a[1]-pivot*math.sin(p[2]))
                    deviation=point_segment(p,a,center)
            if deviation>m.cfg["tracking_margin_m"]:
                print("MAPF tracking",NAMES[i],p,a,q,flush=True)
                return self.stop(now,"TRACK_DEVIATION",i)
            dx,dy=q[0]-p[0],q[1]-p[1]
            dist=math.hypot(dx,dy)
            drive=m.geometry[i]
            vmax,wmax=drive["linear_limit_m_s"],drive["angular_limit_rad_s"]
            following=path[min(self.slot+2,len(path)-1)]
            through=(m.case.get("packing",False) and q[2]==a[2]==following[2] and
                     (q[0]-a[0])*(following[0]-q[0])+(q[1]-a[1])*(following[1]-q[1])>.001)
            intermediate_pivot=(m.case.get("packing") and self.slot+1<len(path)-1 and a[:2]==q[:2] and a[2]!=q[2])
            interior=m.case.get("packing") and self.slot+1<len(path)-1
            yaw_tolerance=.11 if intermediate_pivot or interior else m.cfg["yaw_tolerance_rad"]
            position_tolerance=.025 if interior else m.cfg["goal_tolerance_m"]
            skid_dock=(i==0 and m.case.get("packing") and getattr(m,"cardinal_cbs",False)
                       and self.slot+1>=len(path)-1 and a[:2]!=q[:2] and a[2]==q[2])
            if skid_dock: pivot=m.envelopes.turn_axle(i)
            offset=m.envelopes.offset_pivot(i,tuple(a),tuple(q)) if m.case.get("packing") else None
            turn_sign=0
            anchor=None
            turn_tracking=0.
            forward_only=bool(m.case.get("packing") and m.envelopes.forward)
            if forward_only:
                from forward_drive import dock_alignment_fits,dock_lease_error,follow,line_lease_error,pivot_entry_pose,straight_feedback
                segment=m.envelopes.forward_segment(i,a,q)
                if segment is None:
                    return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                dock_connector=isinstance(segment,DockShift)
                if dock_connector or (through and isinstance(m.envelopes.forward_segment(i,q,following),DockShift)):
                    through=False
                grid_drive=getattr(m.envelopes,"cell_grid",False)
                tracking=m.envelopes.authorized_padding(i,segment,a,q,m.envelopes.cargo[i])
                hull=m.envelopes.padded_hull(i,m.envelopes.cargo[i],0.)[0]
                def line_error(start,end):
                    return line_lease_error(m.envelopes,i,m.envelopes.cargo[i],start,end,p)
                def dock_error(book,upper):
                    return dock_lease_error(m.envelopes,i,m.envelopes.cargo[i],book,p,upper)
                def terminal_alignment():
                    return dock_alignment_fits(m.envelopes,i,segment,p,m.measured_twists[i],q,handover,tracking)
                def handover_braked():
                    # The stopped prediction must fit both leases, including
                    # the sensor/coasting delay already used for obstacle stops.
                    from forward_drive import dock_feedback
                    load=m.envelopes.cargo[i]
                    book=m.envelopes.edge_samples(i,tuple(a),tuple(q))
                    measured_v,_,measured_w=m.measured_twists[i]
                    brake=m.envelopes.braking_path(i,p,measured_v,measured_w,segment)
                    next_pose,next_budget=handover
                    for predicted in brake:
                        if line_lease_error(m.envelopes,i,load,q,next_pose,predicted)>next_budget: return False
                        deviation=dock_feedback(book,predicted,hull)[-1]
                        if deviation>tracking and dock_lease_error(m.envelopes,i,load,book,predicted,deviation)>tracking: return False
                    return True
                handover=None
                pivot_entry=None
                terminal_line=None
                if grid_drive:
                    position_tolerance=min(position_tolerance,m.grid/4)
                    if i==0 and not dock_connector and not segment[0] and segment[1]:
                        # Use the loaded Husky's calibrated pivot only on the
                        # last collinear cells into the actual manipulation goal.
                        goal=path[-1]
                        rolling_pivot=m.envelopes.pivots[i]
                        direction=np.array([math.cos(a[2]),math.sin(a[2])])*math.copysign(1.,segment[1])
                        if (math.dist(p[:2],goal[:2])<=abs(rolling_pivot)+m.grid
                                and m.snap(*goal[:2],math.degrees(goal[2]))==m.goals[i]):
                            tail=path[self.slot:]
                            if all(u[2]==v[2]==a[2] and (u==v or
                                    abs(float(np.dot(np.subtract(v[:2],u[:2]),direction))-m.grid)<1e-7)
                                   for u,v in zip(tail,tail[1:])):
                                terminal_line=(goal,rolling_pivot,m.grid,min(m.cfg["goal_tolerance_m"],m.grid/4),m.cfg["yaw_tolerance_rad"])
                    next_pose=next((point for point in path[self.slot+2:] if point!=q),None)
                    if next_pose is not None:
                        next_segment=m.envelopes.forward_segment(i,q,next_pose)
                        if next_segment is not None and not isinstance(next_segment,DockShift):
                            if next_segment[0]:
                                # The next reservation sweeps the entire pivot
                                # from this cell. Gate the incoming along error
                                # separately from the measured sideways offset.
                                turn_pad=m.envelopes.authorized_padding(i,next_segment,q,next_pose,m.envelopes.cargo[i])
                                pivot_entry=pivot_entry_pose(q,p,hull,m.grid/8,m.grid/2,turn_pad)
                                if pivot_entry:
                                    u,v=(m.snap(*n[:2],math.degrees(n[2])) for n in (q,next_pose))
                                    pivot_entry=(m.envelopes.sweep(i,u,v,m.envelopes.cargo[i])
                                                 and m.envelopes.observed_clear(i,q,next_pose))
                            elif next_segment[1]:
                                next_budget=m.envelopes.authorized_padding(i,next_segment,q,next_pose,m.envelopes.cargo[i])
                                handover=next_pose,next_budget
                    # Constrain measured centre to the booked row/column in grid axes.
                    c,s=math.cos(a[2]),math.sin(a[2])
                    if not dock_connector and a[:2]!=q[:2] and abs(-(p[0]-a[0])*s+(p[1]-a[1])*c)>m.grid/2:
                        return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                if terminal_cell and i in getattr(m,"navigation_step_edges",{}) and dock_reached(m,p,m.goals[i],i):
                    command,done,state=(0.,0.),True,"WAITING_RESERVED"
                elif grid_drive and a==q:
                    if m.snap(*p[:2],math.degrees(q[2]))[:2]!=m.snap(*a[:2],math.degrees(q[2]))[:2] or abs(math.remainder(q[2]-p[2],2*math.pi))>yaw_tolerance:
                        return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                    command,done,state=(0.,0.),True,"WAITING_RESERVED"
                elif grid_drive and segment[0]:
                    # A heading change owns one cell. Keep both drive sides opposed.
                    error=math.remainder(q[2]-p[2],2*math.pi)
                    grid=m.navigation_grid
                    displacement=np.subtract(p[:2],a[:2])
                    if grid is not None: displacement=displacement@grid.axes.T
                    space=min(m.grid/2,m.envelopes.forward["turn_tracking_m"][i])
                    excursion=max(abs(displacement))
                    if excursion>space:
                        return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                    done=abs(error)<m.cfg["yaw_tolerance_rad"]
                    if done and handover:
                        done=(straight_feedback(q,handover[0],p,hull)[0]<=handover[1]
                              or line_error(q,handover[0])<=handover[1])
                    # Reduce tyre scrub before the centre leaves the booked cell.
                    # The measured offset, not a new waypoint, sets the turn speed.
                    yaw_limit=m.turn_speed(i)*max(.25,min(1.,2*(space-excursion)/space))
                    command=(0.,0. if done else max(-yaw_limit,min(yaw_limit,1.8*error)))
                    state="WAITING" if done else "TURNING"
                else:
                    command,done,state=follow(a,q,p,m.envelopes.drive_axle(i,segment[0]),segment,(vmax,wmax),
                        position_tolerance,yaw_tolerance,through,tracking,m.measured_twists[i],hull,
                        grid_line=grid_drive,handover=handover,pivot_entry=pivot_entry,
                        line_error=line_error if grid_drive else None,dock_error=dock_error if grid_drive else None,
                        handover_braked=handover_braked if dock_connector and handover else None,terminal_line=terminal_line,
                        terminal_alignment=terminal_alignment if dock_connector and handover else None)
                if interior and through and not done and not grid_drive:
                    # An interior collinear cell is a reservation boundary. A
                    # cross-track error can be corrected along the following
                    # booked edge, provided both whole-body tubes contain it.
                    c,s=math.cos(q[2]),math.sin(q[2])
                    along=(q[0]-p[0])*c+(q[1]-p[1])*s
                    side=abs((p[1]-q[1])*c-(p[0]-q[0])*s)
                    angle=abs(math.remainder(q[2]-p[2],2*math.pi))
                    hull=m.envelopes.padded_hull(i,m.envelopes.cargo[i],0.)[0]
                    displacement=side+2*np.linalg.norm(hull,axis=1).max()*math.sin(angle/2)
                    next_seg=m.envelopes.forward_segment(i,q,following)
                    if next_seg and abs(along)<.012 and displacement+abs(along)<min(
                            m.envelopes.authorized_padding(i,segment,a,q,m.envelopes.cargo[i]),
                            m.envelopes.authorized_padding(i,next_seg,q,following,m.envelopes.cargo[i])):
                        command,done,state=(0.,0.),True,"RESERVED_STRAIGHT_HANDOVER"
                if state=="FORWARD_EDGE_REPLAN":
                    self.event(now,f"FORWARD_TRACK {NAMES[i]} edge={a,q} pose={p}")
                    return self.stop(now,state,i)
            else:
                if offset:
                    anchor,_,_,angle=offset
                    if not m.envelopes.offset_clear(i,tuple(a),tuple(q),m.envelopes.cargo[i]):
                        return self.stop(now,"TURN_TUBE_EXIT",i)
                    turn_sign=1 if angle>0 else -1
                    pivot=m.envelopes.turn_axle(i)
                if m.case.get("packing") and a[:2]==q[:2] and abs(abs(math.remainder(q[2]-a[2],2*math.pi))-math.pi)<1.e-6:
                    turn_sign=m.envelopes.turnaround(i,*a[:2],a[2],m.envelopes.cargo[i])
                    if not turn_sign: return self.stop(now,"TURN_TUBE_EXIT",i)
                    pivot=m.envelopes.turn_axle(i)
                if turn_sign:
                    from footprint import PIVOT_TRACK_M,OFFSET_TRACK_M
                    turn_tracking=OFFSET_TRACK_M if offset else m.envelopes.turn_spec(i,*a[:2],a[2],m.envelopes.cargo[i])[1]
                command,done,state=self.followers[i].command((self.epoch,self.slot),a,q,p,(vmax,wmax),
                    position_tolerance,yaw_tolerance,pivot,
                    packing=m.case.get("packing",False),through=through,terminal=self.slot+1>=len(path)-1,turn_sign=turn_sign,skid_dock=skid_dock,turn_anchor=anchor,turn_tracking=turn_tracking)
            if state=="TURN_TUBE_EXIT":
                # Brake both clients before replacing a turn anchor. Estimate
                # the actual drive axle from odometry, then admit a new grid
                # vertex only through the same footprint and joint CBS checks.
                yaw_error=abs(math.remainder(q[2]-p[2],2*math.pi))
                cell=m.snap(*p[:2],math.degrees(q[2]))
                waypoint=(*m.xy(cell),q[2])
                gap=math.dist(p[:2],waypoint[:2])
                if yaw_error<.08 and gap<=.035:
                    # Braking may leave the body on an adjacent grid row after
                    # its heading is established. Rebook from that actual pose.
                    other=(poses[1-i],poses[1-i])
                    pair=[(p,waypoint),other] if i==0 else [other,(p,waypoint)]
                    if (m.envelopes.valid(i,*p,.032,m.envelopes.cargo[i],True) and
                        m.envelopes.valid(i,*waypoint,.032+gap,m.envelopes.cargo[i],True) and
                        m.envelopes.observed_clear(i,p,waypoint) and not m.envelopes.clash(pair,tracking=gap)):
                        answer=self.stop(now,"TURN_FINISH_REJOIN",i)
                        self.resume_gates.pop(i,None)
                        self.event(now,f"REBOOK_MEASURED_BODY {NAMES[i]} {cell}, error {gap:.3f} m")
                        return answer
                if turn_sign and a[:2]==q[:2]:
                    axle=(p[0]+pivot*math.cos(p[2]),p[1]+pivot*math.sin(p[2]))
                    cell=m.snap(*axle,math.degrees(a[2]))
                    center=m.xy(cell)
                    start=(*center,a[2])
                    end=(*center,q[2])
                    radial=math.dist(axle,center)
                    other=(poses[1-i],poses[1-i])
                    pair=[(start,end),other] if i==0 else [other,(start,end)]
                    if (center!=a[:2] and radial<turn_tracking-.010 and
                        m.envelopes.turnaround(i,*center,a[2],m.envelopes.cargo[i])==turn_sign and
                        m.envelopes.observed_clear(i,start,end) and not m.envelopes.clash(pair)):
                        answer=self.stop(now,"TURN_REANCHOR",i)
                        self.resume_gates[i]=start,end
                        self.event(now,f"REBOOK_MEASURED_AXLE {NAMES[i]} {a[:2]} -> {center}")
                        return answer
                answer=self.stop(now,state,i)
                # A client which cannot rejoin may not monopolize the planner.
                # Physics keeps the stopped chassis, load and extended arms occupied.
                self.persistent_block=state
                self.blocked_actor=i
                return answer
            next_move_index=min(self.slot+2,len(path)-1)
            while next_move_index<len(path)-1 and path[next_move_index]==q:
                next_move_index+=1
            next_move=path[next_move_index]
            next_pivot=(next_move[:2]==q[:2] and next_move[2]!=q[2])
            approach_angle=abs(math.remainder(p[2]-q[2],2*math.pi))
            pivot_settled=turn_sign and self.followers[i].phase=="settle" and approach_angle<.035 and dist<min(.05,turn_tracking)
            if (not forward_only and not done and interior and (pivot_settled or curved(a,q) and next_move_index==self.slot+2) and
                    next_move[:2]!=q[:2] and next_move[2]==q[2] and approach_angle<.10 and dist<.095):
                # A reverse dock exit can continue directly down its reserved straight.
                # Certify the tracking tube from the measured endpoint including yaw drift.
                from local_geometry import extent
                lo,hi=extent(m.models[i],m.envelopes.cargo[i])
                radius=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
                extra=dist+2*radius*math.sin(approach_angle/2)
                pp=self.plan[1-i]
                clearance=True
                for t in range(self.slot,next_move_index):
                    edge=(q,next_move) if t==next_move_index-1 else (q,q)
                    peer=pp[min(t,len(pp)-1)],pp[min(t+1,len(pp)-1)]
                    pair=[edge,peer] if i==0 else [peer,edge]
                    if m.envelopes.clash(pair,tracking=extra) or not m.envelopes.station_clear(i,*edge,m.envelopes.station_work):
                        clearance=False
                        break
                continuation=np.asarray(next_move[:2])-q[:2]
                steps=1+math.ceil(np.linalg.norm(continuation)/.025)
                if (extra<m.cfg["tracking_margin_m"] and not m.dynamic and clearance and
                        all(m.envelopes.valid(i,*(np.asarray(q[:2])+u*continuation),q[2],
                                              .032+extra,m.envelopes.cargo[i],True) for u in np.linspace(0,1,steps))):
                    command,done,state=(0.,0.),True,"RESERVED_STRAIGHT_HANDOVER"
            if (not forward_only and not done and interior and next_pivot and curved(a,q)
                    and approach_angle<.10 and dist<.050):
                # The next edge is a pivot, not a manipulation dock. Validate the entire turn
                # translated to the measured center before handing the axle to its pivot servo.
                offset=(p[0]-q[0],p[1]-q[1])
                turn=math.remainder(next_move[2]-p[2],2*math.pi)
                pivot=m.envelopes.pivots[i]
                peer=1-i
                pp=self.plan[peer]
                def occupied(t): return pp[min(t,len(pp)-1)],pp[min(t+1,len(pp)-1)]
                peer_edge=occupied(next_move_index-1)
                swept=((p[0],p[1],p[2]),(q[0]+offset[0],q[1]+offset[1],next_move[2]))
                pair=[swept,peer_edge] if i==0 else [peer_edge,swept]
                hold=(p,p)
                can_hold=all(not m.envelopes.clash([hold,occupied(t)] if i==0 else [occupied(t),hold])
                             for t in range(self.slot,next_move_index-1))
                if (can_hold and not m.envelopes.clash(pair) and m.envelopes.observed_clear(i,*swept) and
                    all(m.envelopes.valid(i,p[0]-r*math.cos(h),p[1]-r*math.sin(h),h,.055,m.envelopes.cargo[i])
                        for h in np.linspace(p[2],p[2]+turn,17) for r in (0.,pivot/2,pivot))):
                    command,done,state=(0.,0.),True,"RESERVED_PIVOT_HANDOVER"
            if state=="MOVING" and abs(command[0])>.08:
                ref=self.progress[i]
                if ref is None or ref[2]!=self.slot:
                    self.progress[i]=(now,p[:2],self.slot)
                elif now-ref[0]>=1.5:
                    if math.dist(ref[1],p[:2])<.025:
                        return self.stop(now,"DRIVE_STALLED",i)
                    self.progress[i]=(now,p[:2],self.slot)
            else:
                self.progress[i]=None
            if done and dist>m.cfg["tracking_margin_m"]-.02:
                return self.stop(now,"TRACK_DEVIATION",i)
            if done and self.slot+1>=len(path)-1 and dist>.09:
                m.approach.add(i)
                return self.stop(now,"GOAL_POSITION_ERROR")
            length=math.dist(a[:2],q[:2])
            if self.slot<len(self.durations) and length>.01:
                elapsed=now-self.times[self.slot]
                duration=self.durations[self.slot]
                progress=max(0.,min(1.,1-dist/length))
                self.max_progress_lag=max(self.max_progress_lag,elapsed-duration*progress)
                if (not done and length>.21 and dist>2*m.cfg["goal_tolerance_m"] and
                        dist-m.cfg["goal_tolerance_m"]>vmax*(duration-elapsed)+.025):
                    return self.stop(now,"SCHEDULE_DELAY",i)
            if done and m.case.get("packing") and (self.slot+1<len(path)-1 or dist<=m.cfg["goal_tolerance_m"]):
                started=self.edge_clock[i][1]
                if a!=q and started is not None:
                    m.envelopes.observe_edge(i,a,q,now-started)
                    self.edge_clock[i]=(edge_key,None)
                self.settled_edges[i]=((self.epoch,self.slot),tuple(p))
            if done and terminal_cell and not dock_reached(m,p,m.goals[i],i):
                return self.stop(now,"DOCK_REENTRY_REQUIRED",i)
            reached.append(done)
            if done and self.slot+1>=len(path)-1 and self.arrival[i] is None:
                self.arrival[i]=now
            self.states[i]="ARRIVED" if done and self.slot+1>=len(path)-1 else state
            if i in self.pending_entries and a!=q and any(command):
                source,end=(m.snap(*v[:2],math.degrees(v[2])) for v in (a,q))
                if not m.envelopes.entry_certified(i,p,poses[1-i],source,end):
                    return self.stop(now,"FORWARD_EDGE_REPLAN",i)
                self.pending_entries.pop(i)
                for entry in self.history[-1].get("measured_entries",()):
                    if entry["robot"]==i: entry["first_command_pose"]=tuple(p)
            commands.append(command)
        if m.case.get("packing") and any(abs(v)+abs(w)>.005 for v,w in commands):
            if self.dock_adjustments:
                correction=self.dock_clearance_command(now,poses,commands,continuing=True)
                if correction: return correction
            safe,blocked=self.braking_commands(poses,commands)
            if safe is None:
                correction=self.dock_clearance_command(now,poses,commands)
                if correction: return correction
                return self.stop(now,"BRAKING_PATH_BLOCKED",blocked)
            commands=safe
        if getattr(m,"advance_disjoint",False) and self.slot<len(self.durations):
            from advance_reservation import advance
            if advance(self,now,poses,reached):
                return self._step(now,poses,scans)
        if m.case.get("packing"):
            self.record_follow_wait(now,[done and not all(reached) and i not in m.holds and i not in self.temp_holds
                                         and self.slot+1<len(self.plan[i]) and self.plan[i][self.slot]!=self.plan[i][self.slot+1]
                                         for i,done in enumerate(reached)])
        if (m.case.get("packing") and self.slot<len(self.durations) and all(reached)
                and self.times[self.slot]+.20<=now<self.times[self.slot+1]):
            # Both measured footprints have cleared the edge. Move the entire remaining
            # joint timetable together, including WAIT and terminal reservations.
            saved=self.times[self.slot+1]-now
            self.times[self.slot+1:]-=saved
            self.history[-1]["times"]=self.times.tolist()
        if self.slot<len(self.durations) and now>=self.times[self.slot+1]:
            if not all(reached):
                self.max_late=max(self.max_late,now-self.times[self.slot+1])
                return self.stop(now,"MISSED_RESERVATION")
            self.slot+=1
            if (m.case.get("packing") and self.slot>=len(self.durations) and
                    any(i not in m.holds and i not in self.temp_holds and
                        m.snap(*p[-1][:2],math.degrees(p[-1][2]))!=m.goals[i] for i,p in enumerate(self.plan))):
                return self.stop(now,"APPROACH_PREFIX_COMPLETED")
            if self.retained:
                from retained_route import join
                join(self,now,poses)
                if self.plan is None: return ZERO
            if getattr(m,"advance_disjoint",False) and self.temp_holds and not self.retained:
                from retained_route import resume_hint
                resume_hint(self,now,poses)
            if (m.case.get("packing") and self.temp_holds and not self.retained and not m.holds and
                    m.goals==[m.snap(*m.docks[i][name]) for i,name in enumerate(("husky_final","jackal_final"))]):
                wait=next(iter(self.temp_holds))
                leader=1-wait
                signature=(tuple(m.goals),tuple(m.dock_requested_at),wait)
                # A stationary reservation needed to get out of table1 must not lock
                # its owner until the peer reaches table3. Reopen CBS at a jointly
                # completed edge once the measured loaded bodies clear a full turn.
                p=poses[leader]
                if (self.reopened_carton_approach!=signature and abs(math.sin(p[2]))<.13 and
                    math.dist(p[:2],poses[wait][:2])>sum(m.radii)+m.grid):
                    self.reopened_carton_approach=signature
                    return self.stop(now,"TABLE1_EXIT_CLEARED")
            if m.case.get("packing") and self.slot<len(self.durations) and all(reached):
                # Dispatch the next jointly released segment on this control tick.
                return self._step(now,poses,scans)
            return ZERO
        return commands

    def update_scans(self,now,scans,poses):
        # Each optional fifth element contains the other robot's pose at this scan's stamp.
        peers=[scans[1-i][4] if len(scans[1-i])>4 else poses[i] for i in range(2)]
        self.obs.update(now,[s[:4] for s in scans],peers)
