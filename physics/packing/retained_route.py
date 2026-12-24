"""Replan one changed job against a peer's still-valid timed suffix, at a reserved boundary."""
import copy
import math
import time
from concurrent.futures import CancelledError
import numpy as np
from planner import cbs,low_level,first_conflict,SearchLimit,NAMES

def snap(m,p):
    return m.snap(p[0],p[1],math.degrees(p[2]))

def edge(path,j):
    return path[min(j,len(path)-1)],path[min(j+1,len(path)-1)]

def pair(i,changed,peer):
    return [changed,peer] if i==0 else [peer,changed]


def retained_prefix(m,i,start,installed):
    """Book a safe approach while both requested terminal footprints overlap."""
    peer=1-i
    fixed=[snap(m,p) for p in installed]
    if any(math.dist(m.grid_pose(s),p)>1e-6 for s,p in zip(fixed,installed)): return None
    if not m.envelopes.grid_clash([(g,g) for g in m.goals]): return None
    if not all(m.packing_step(peer,a,b) for a,b in zip(fixed,fixed[1:])): return None
    route=low_level(m,i,start,())
    if not route: return None
    original=m.goals[i]
    try:
        for k in range(len(route)-1,0,-1):
            if m.search_cancelled(): raise CancelledError()
            if time.monotonic()>m.search_deadline: raise SearchLimit("retained prefix budget")
            m.goals[i]=route[k]
            if m.envelopes.grid_clash([(q,q) for q in m.goals]): continue
            candidate=pair(i,route[:k+1],fixed)
            if first_conflict(m,candidate) is not None: continue
            proven,_=cbs(m,pair(i,start,fixed[0]),candidate)
            if proven: return proven[i]
    finally:
        m.goals[i]=original
    return None

def alignment_entry(m,i,p,nominal):
    """Approve a short measured-to-grid connector, including rotation about the skid axle."""
    from local_geometry import extent
    delta=math.remainder(nominal[2]-p[2],2*math.pi)
    distance=math.dist(p[:2],nominal[:2])
    lo,hi=extent(m.models[i],m.envelopes.cargo[i])
    radius=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
    sweep=2*abs(math.sin(delta/2))
    if distance>.028 or distance+radius*sweep>=m.cfg["tracking_margin_m"]-.025:
        return False
    margin=.032+m.envelopes.pivots[i]*sweep
    return (m.envelopes.observed_clear(i,p,nominal) and
            all(m.envelopes.valid(i,p[0]+t*(nominal[0]-p[0]),p[1]+t*(nominal[1]-p[1]),
                                  p[2]+t*delta,margin,m.envelopes.cargo[i])
                for t in np.linspace(0.,1.,1+max(2,math.ceil(abs(delta)/.03)))))


def release_completed_waits(core,now,poses,stopped):
    """Retain the peer's live edge and spatial route, remove waits owned by a parked robot."""
    m=core.m
    i=1-stopped
    path=core.plan[i]
    j=core.slot
    if j+2>=len(path) or stopped not in m.holds: return False
    # The two-client scheduler has no third moving base. A held client's new
    # departure/arm/load revision revalidates reservations before it can move.
    hold=(tuple(poses[stopped]),tuple(poses[stopped]))
    indices=[j+1]
    for k in range(j+2,len(path)):
        if path[k]!=path[indices[-1]]: indices.append(k)
    if len(indices)==len(path)-j-1: return False
    kept=path[:j+1]+[path[k] for k in indices]
    for t in range(j,len(kept)):
        e=edge(kept,t)
        if m.envelopes.clash(pair(i,e,hold)) or not m.envelopes.observed_clear(i,*e): return False
    core.plan[i]=kept
    core.durations=core.durations[:j+1]+[core.durations[k-1] for k in indices[1:]]
    core.times=np.r_[core.times[:j+2],core.times[j+1]+np.cumsum(core.durations[j+1:])]
    core.history[-1].update(paths=core.plan,times=core.times.tolist())
    from route_contract import record_route_geometry
    record_route_geometry(core.history[-1],m.envelopes,core.slot)
    core.event(now,"RELEASE_PARKED_PEER_WAITS "+NAMES[i]+" slots="+str(len(path)-len(kept)))
    return True

def finish_interrupted(core,now,poses):
    """Resume a partially traversed dock curve without taking the peer off its route."""
    if not core.temp_holds or core.retained:
        return False
    m=core.m
    for i,segment in core.resume_gates.items():
        if i not in core.temp_holds or i not in core.resource_wait or i in m.holds:
            continue
        start,end=segment
        if snap(m,end)!=m.goals[i]:
            continue
        from dock_curve import curved,trace
        current=tuple(poses[i])
        peer=1-i
        p=core.plan[peer][core.slot:] or [core.plan[peer][-1]]
        certified=None
        if m.envelopes.cell_grid:
            certified=m.envelopes.forward_segment(i,tuple(start),tuple(end))
            if certified is None: continue
            cloud=m.envelopes.edge_samples(i,start,end)
        elif curved(start,end):
            cloud=trace(tuple(start),tuple(end),m.envelopes.pivots[i])
        else:
            cloud=[(start[0]+t*(end[0]-start[0]),start[1]+t*(end[1]-start[1]),start[2])
                   for t in np.linspace(0.,1.,33)]
        from local_geometry import extent
        lo,hi=extent(m.models[i],m.envelopes.cargo[i])
        radius=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
        margin=min(math.dist(current[:2],n[:2])+2*radius*abs(math.sin((current[2]-n[2])/2)) for n in cloud)
        allowed=(m.envelopes.authorized_padding(i,certified,tuple(start),tuple(end),m.envelopes.cargo[i])
                 if certified is not None else m.cfg["tracking_margin_m"])
        if margin>=allowed:
            continue
        occupied=(current,current)
        traversed=(start,end)
        if (not m.envelopes.sweep(i,snap(m,start),snap(m,end),m.envelopes.cargo[i])
                or not m.envelopes.valid(i,*current,.032,m.envelopes.cargo[i],refine_pixels=m.envelopes.cell_grid)
                or not all(m.envelopes.observed_clear(i,*e) for e in (occupied,traversed))
                or m.envelopes.clash(pair(i,traversed,edge(p,0)),tracking=margin)
                or m.envelopes.clash(pair(i,traversed,(poses[peer],poses[peer])),tracking=margin)
                or any(m.envelopes.clash(pair(i,(end,end),edge(p,t))) for t in range(len(p)))):
            continue
        # Keep the original tangent and actual feedback. The follower continues
        # from the axle's nearest point on the retained curve.
        splice(core,now,i,[tuple(start),tuple(end)])
        del core.resume_gates[i]
        core.event(now,"RESUME_CERTIFIED_DOCK_EDGE "+NAMES[i])
        return True
    return False


def retain(core,now,poses,i):
    m=core.m
    peer=1-i
    if (not getattr(m,"retain_peer",False) or not core.plan or not core.pool or core.pending
            or core.retained or peer in core.temp_holds or peer in core.resource_wait or peer in m.holds or core.slot+1>=len(core.plan[peer])):
        return False
    path=core.plan[peer]
    # A CBS approach may already have a safe interim endpoint. Preserve its
    # grant as long as the underlying job still requests the same dock.
    if snap(m,path[-1])!=m.goals[peer] and (not core.requested_goals or core.requested_goals[peer]!=m.goals[peer]):
        return False
    stopped=tuple(poses[i])
    hold=(stopped,stopped)
    for j in range(core.slot,len(path)):
        segment=edge(path,j)
        if m.envelopes.clash(pair(i,hold,segment)) or not m.envelopes.observed_clear(peer,*segment):
            path=path[:j+1]
            break
    while len(path)>core.slot+1 and (m.envelopes.clash(pair(i,hold,(path[-1],path[-1]))) or
                                      not m.envelopes.observed_clear(peer,path[-1],path[-1])):
        path=path[:-1]
    if len(path)<=core.slot+1: return False
    start=snap(m,stopped)
    if i not in m.holds and not alignment_entry(m,i,stopped,m.grid_pose(start)):
        return False
    if i in core.resource_wait:
        begin,why=core.resource_wait.pop(i)
        core.wait_seconds[i]+=now-begin
        core.wait_intervals.append(dict(robot=NAMES[i],start=begin,end=now,duration_s=now-begin,
                                        reason=why,geometry=core.wait_geometry.pop(i,None)))
    core.temp_holds.pop(i,None)
    original=core.plan
    core.plan=[list(p) for p in original]
    core.plan[i]=[stopped]
    core.plan[peer]=list(path)
    last=len(path)-1
    core.durations=core.durations[:last]
    core.times=core.times[:last+1]
    core.history.append(dict(core.history[-1],paths=core.plan,times=core.times.tolist(),
                             retained=NAMES[peer],changed=NAMES[i]))
    from route_contract import record_route_geometry
    record_route_geometry(core.history[-1],m.envelopes,core.slot)
    core.settled_edges.pop(i,None)
    core.event(now,"RETAIN_ROUTE "+NAMES[peer]+" changed="+NAMES[i])
    if i in m.holds:
        release_completed_waits(core,now,poses,i)
        return True
    isolated=copy.copy(m)
    for key in ("goals","holds","radii","dynamic","approach","dock_requested_at"):
        setattr(isolated,key,copy.deepcopy(getattr(m,key)))
    isolated.envelopes=copy.copy(m.envelopes)
    for key in ("cargo","workspace","station_work","lanes","segments","dock_legs","edge_rates","transit_hulls","loaded_hulls","table_sections","parked_regions","rejected_edges","recovery_entries"):
        setattr(isolated.envelopes,key,copy.deepcopy(getattr(m.envelopes,key)))
    isolated.envelopes.terminal_shapes=m.envelopes.terminal_shapes.copy()
    isolated.envelopes.m=isolated
    isolated.clear_for=isolated.envelopes.clear
    isolated.packing_step=isolated.envelopes.step
    fixed=[snap(m,p) for p in path[core.slot+1:]]
    isolated.goals[peer]=fixed[-1]
    revision=core.revision
    installed_peer=tuple(tuple(point) for point in path[core.slot:])
    peer_pose=tuple(poses[peer])
    def solve():
        isolated.search_cancelled=lambda:core.revision!=revision
        isolated.search_deadline=time.monotonic()+4.
        tic=time.perf_counter()
        if getattr(isolated,"cardinal_cbs",False):
            # Only give CBS a seed made from the peer's previously certified
            # grid edges. Validate again with today's cargo and occupancy.
            from initial_approach import valid_edge
            seed=[fixed[0]]
            for end in fixed[1:]:
                begin=seed[-1]
                if isolated.envelopes.cell_grid:
                    # Keep the original adjacent edge or explicit docking lease.
                    # A chord between its terminal cells has a different swept hull.
                    if not valid_edge(isolated,peer,begin,end):
                        return None,None,time.perf_counter()-tic
                    seed.append(end)
                    continue
                dx,dy=end[0]-begin[0],end[1]-begin[1]
                if dx and dy or (dx or dy) and end[2]!=begin[2]:
                    return None,None,time.perf_counter()-tic
                count=max(1,abs(dx)+abs(dy))
                for step in range(1,count+1):
                    q=(begin[0]+step*(dx//count),begin[1]+step*(dy//count),end[2])
                    if not valid_edge(isolated,peer,seed[-1],q):
                        return None,None,time.perf_counter()-tic
                    seed.append(q)
            try:
                joint,_=cbs(isolated,pair(i,start,fixed[0]),pair(i,None,seed))
                if not joint and isolated.envelopes.cell_grid:
                    # Recheck the incumbent's currently occupied edge as well as
                    # its suffix. The demander may move to a certified prefix
                    # before the incumbent has reached its next cell.
                    partial=retained_prefix(isolated,i,start,installed_peer)
                    if partial: return partial,partial,time.perf_counter()-tic
            except (SearchLimit,CancelledError):
                joint=None
            compact=isolated.envelopes.independent_segments(joint)[i] if joint else None
            return compact,compact,time.perf_counter()-tic
        if getattr(isolated,"advance_disjoint",False):
            # A stationary client may join the current live edge as soon as its
            # complete new route clears the retained peer. Separate worker time
            # from the measured feedback and obstacle check in join().
            for candidate in cached_candidates(isolated,i,start,peer_pose):
                points=[isolated.grid_pose(q) for q in candidate]
                if (len(points)>1
                        and not isolated.envelopes.clash(pair(i,edge(points,0),(peer_pose,peer_pose)))
                        and all(not isolated.envelopes.clash(pair(i,edge(points,j),edge(installed_peer,j)))
                                and isolated.envelopes.observed_clear(i,*edge(points,j))
                                for j in range(max(len(points),len(installed_peer))))):
                    return candidate,candidate,time.perf_counter()-tic
        try: route=low_level(isolated,i,start,(),reserved=fixed)
        except (CancelledError,SearchLimit): route=None
        compact=None
        if route and getattr(isolated,"advance_disjoint",False):
            compact=isolated.envelopes.independent_segments(pair(i,route,[fixed[0]]))[i]
        return route,compact,time.perf_counter()-tic
    core.temp_holds={i:stopped}
    core.resource_wait[i]=(now,"기존 예약 간선 완료 및 새 경로 접속")
    core.retained=(core.pool.submit(solve),i,start,now,frozenset(m.dynamic))
    return True

def join(core,now,poses,early=False):
    """Admit a computed suffix if it can coexist with the complete live peer edge."""
    future,i,start,requested,obstacles=core.retained
    if not future.done():
        if not early and core.slot>=len(core.plan[1-i])-1:
            core.stop(now,"RETAINED_SUFFIX_ENDED")
        return
    m=core.m
    if early:
        key=(future,core.slot,frozenset(m.dynamic))
        if key==getattr(core,"tested_early_join",None): return
        core.tested_early_join=key
    else:
        core.retained=None
    route,compact,seconds=future.result()
    if early: route=compact
    if not early: core.retained_search_wall_s+=seconds
    if not early and getattr(m,"advance_disjoint",False) and m.goals[1]==m.snap(*m.docks[1]["jackal_final"]):
        if resume_hint(core,now,poses):
            return
    ok=bool(route and obstacles==frozenset(m.dynamic) and snap(m,poses[i])==start)
    base=core.slot
    if ok:
        changed=[m.grid_pose(s) for s in route]
        peer=core.plan[1-i][base:] or [core.plan[1-i][-1]]
        from dock_curve import curved
        if getattr(m,"cardinal_cbs",False):
            ok=(alignment_entry(m,i,poses[i],changed[0]) and
                abs(math.remainder(poses[i][2]-changed[0][2],2*math.pi))<=.14)
        elif abs(math.remainder(poses[i][2]-changed[0][2],2*math.pi))>.045:
            if alignment_entry(m,i,poses[i],changed[0]):
                changed.insert(0,tuple(poses[i]))
            else:
                ok=False
        elif len(changed)>1 and curved(changed[0],changed[1]):
            entry=(tuple(poses[i]),changed[0])
            ok=(math.dist(entry[0][:2],entry[1][:2])<=.028
                and abs(math.remainder(entry[0][2]-entry[1][2],2*math.pi))<=.06
                and not m.envelopes.clash(pair(i,entry,edge(peer,0)))
                and m.envelopes.observed_clear(i,*entry)
                and m.envelopes.valid(i,*entry[0],.032,m.envelopes.cargo[i]))
        else:
            changed[0]=tuple(poses[i])
        if early and (len(changed)<2 or changed[0]==changed[1] or
                m.envelopes.clash(pair(i,edge(changed,0),(poses[1-i],poses[1-i])))):
            return
        for t in range(max(len(changed),len(peer))):
            a,b=edge(changed,t)
            if m.envelopes.clash(pair(i,(a,b),edge(peer,t))) or not m.envelopes.observed_clear(i,a,b):
                ok=False
                break
    if not ok:
        if early: return
        if getattr(m,"advance_disjoint",False) and resume_hint(core,now,poses):
            return
        core.stop(now,"RETAINED_ROUTE_CONFLICT")
        return
    if early:
        core.retained=None
        core.retained_search_wall_s+=seconds
        core.event(now,"EARLY_JOIN_VERIFIED "+NAMES[i])
    splice(core,now,i,changed)


def splice(core,now,i,changed):
    m=core.m
    base=core.slot
    core.temp_holds.pop(i,None)
    begin,reason=core.resource_wait.pop(i)
    core.wait_intervals.append(dict(robot=NAMES[i],start=begin,end=now,duration_s=now-begin,reason=reason))
    core.wait_seconds[i]+=now-begin
    core.plan=[list(p) for p in core.plan]
    core.plan[i]=[changed[0]]*base+changed
    core.progress[i]=None
    core.followers[i].key=None
    core.settled_edges.pop(i,None)
    budgets=list(core.durations[:base])
    for j in range(base,max(map(len,core.plan))-1):
        budget=2.
        for k,path in enumerate(core.plan):
            a,b=edge(path,j)
            needed=(m.cfg["slot_s"] if a[2]!=b[2] else
                    16.+1.65*math.dist(a[:2],b[:2])/m.geometry[k]["linear_limit_m_s"])
            if m.envelopes.cell_grid and math.dist(a[:2],b[:2])>m.grid+1e-6:
                kind,duration=m.envelopes.edge_model(k,a,b)
                if kind[0] in ("dock_approach","dock_departure"):
                    needed=max(needed,m.cfg["slot_s"],4.+2.*duration)
            budget=max(budget,needed)
        budgets.append(budget)
    core.durations=budgets
    core.times=np.r_[core.times[:base],now,now+np.cumsum(budgets[base:])]
    core.history.append(dict(epoch=core.epoch,nodes=1,times=core.times.tolist(),paths=core.plan,
                             retained=NAMES[1-i],changed=NAMES[i]))
    from route_contract import record_route_geometry
    record_route_geometry(core.history[-1],m.envelopes)
    core.event(now,"JOIN_CHANGED_ROUTE "+NAMES[i])



def cached_candidates(m,i,state,peer_pose):
    """Spatial hints are candidates only. Validate each edge for this load and map."""
    from initial_approach import valid_edge
    hints=getattr(m,"carton_hints",None)
    if hints is None:
        from pathlib import Path
        import yaml
        hints=yaml.safe_load(Path(__file__).with_name("approach_hints.yaml").read_text())
        m.carton_hints=hints
    if not hasattr(m,"shuttle_candidates"):
        import json
        file=m.run/"initial_approach.json"
        m.shuttle_candidates=json.loads(file.read_text()) if file.is_file() else []
    rows=[pair_paths[i] for pair_paths in m.shuttle_candidates]
    rows.extend(hints.get(str(i)+"_"+"_".join(map(str,m.goals[i])),[]))
    for raw in rows:
        path=[tuple(s) for s in raw]
        if state not in path or path[-1]!=m.goals[i]:
            continue
        path=path[path.index(state):]
        if len(path)<2 or not all(valid_edge(m,i,a,b) for a,b in zip(path,path[1:])):
            continue
        peer_cell=snap(m,peer_pose)
        compact=m.envelopes.independent_segments(pair(i,path,[peer_cell]))[i]
        yield compact


def resume_hint(core,now,poses):
    """Join a measured, validated approach at the current peer reservation boundary."""
    if getattr(core.m,"cardinal_cbs",False): return False
    if len(core.temp_holds)!=1 or not core.plan or core.retained:
        return False
    m=core.m
    i=next(iter(core.temp_holds))
    if i in m.holds or i not in core.resource_wait:
        return False
    state=snap(m,poses[i])
    nominal=m.grid_pose(state)
    if not alignment_entry(m,i,poses[i],nominal):
        return False
    peer_path=core.plan[1-i][core.slot:] or [core.plan[1-i][-1]]
    for compact in cached_candidates(m,i,state,poses[1-i]):
        changed=[m.grid_pose(s) for s in compact]
        # Keep the certified gate endpoints. Replacing the nominal start yaw with
        # feedback changes a calibrated S-curve into a straight edge in dock_curve.
        entry=(tuple(poses[i]),changed[0])
        if abs(math.remainder(entry[0][2]-entry[1][2],2*math.pi))>.045:
            changed.insert(0,entry[0])
        if (m.envelopes.clash(pair(i,entry,edge(peer_path,0)))
                or not m.envelopes.observed_clear(i,*entry)
                or not m.envelopes.valid(i,*entry[0],.032,m.envelopes.cargo[i])):
            continue
        for t in range(max(len(changed),len(peer_path))):
            a,b=edge(changed,t)
            if m.envelopes.clash(pair(i,(a,b),edge(peer_path,t))) or not m.envelopes.observed_clear(i,a,b):
                break
        else:
            if m.envelopes.clash(pair(i,edge(changed,0),(poses[1-i],poses[1-i]))):
                continue
            splice(core,now,i,changed)
            core.event(now,"REOPEN_CLEAR_APPROACH "+NAMES[i])
            return True
    return False
