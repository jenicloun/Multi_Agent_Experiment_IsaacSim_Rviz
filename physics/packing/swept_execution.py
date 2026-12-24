"""Measured tracking and time reservations for the navigation-only mission."""
from concurrent.futures import ThreadPoolExecutor
import copy
import hashlib
import json
import math
import os
import time
from pathlib import Path

import numpy as np

from coordinator import Coordinator, ZERO
from planner import NAMES
from swept_route import crossed_cells
from cardinal_passage import corners, merge
from swept_parts import measured_clash
from swept_timing import booked_curve_speeds,travel_seconds,profile
from swept_schedule import Block, build_blocks, reconnect, reserve, stopped_rejoin

from assets import CFG,EXACT
import vertex_route
DOCK_SEQUENCE=tuple(map(tuple,CFG.get("navigation_itinerary",(("husky_table1","husky_table2","husky_table1","husky_table2"),("jackal_direct",)))))


def wrap(angle):
    return (angle+np.pi)%(2*np.pi)-np.pi


def body_error(block,pose,hull):
    """Maximum map-axis displacement of corresponding measured hull vertices."""
    p=block.poses
    if "vertex" in block.reference:
        # Project onto the continuous approved primitive, never across a
        # corner. Compare the actual body, including all of its orientation
        # error, instead of introducing a half-sample quantization error.
        a,z=p[0],p[-1]
        if block.gear:
            v=z[:2]-a[:2]
            t=float(np.clip((pose[:2]-a[:2])@v/max(1.e-15,v@v),0.,1.))
            q=a+t*(z-a)
        else:
            delta=wrap(z[2]-a[2])
            t=float(np.clip(wrap(pose[2]-a[2])/delta,0.,1.)) if abs(delta)>1.e-10 else 0.
            q=np.array([*a[:2],a[2]+t*delta])
        p=np.vstack((p,q))
    dc=np.cos(p[:,2])-math.cos(pose[2])
    ds=np.sin(p[:,2])-math.sin(pose[2])
    err_x=p[:,0,None]-pose[0]+dc[:,None]*hull[:,0]-ds[:,None]*hull[:,1]
    err_y=p[:,1,None]-pose[1]+ds[:,None]*hull[:,0]+dc[:,None]*hull[:,1]
    err=np.maximum(abs(err_x).max(axis=1),abs(err_y).max(axis=1))
    index=int(err.argmin())
    if index==len(block.poses):
        return float(err[index]),int(round(t*(len(block.poses)-1)))
    return float(err[index]),index


def on_final_dock_line(m,route,pose):
    """Allow feedback to resume a stopped, aligned carton on its last booked straight."""
    first,last=route[0],route[-1]
    if last.arrival not in ("husky_final","jackal_final") or not first.gear or not first.reference:
        return False
    if any(b.reference!=first.reference or b.gear!=first.gear for b in route):
        return False
    goal=last.poses[-1]
    yaw=goal[2]
    if abs(wrap(pose[2]-yaw))>=m.cfg["yaw_tolerance_rad"]: return False
    axis=np.array([math.cos(yaw),math.sin(yaw)])*first.gear
    transverse=np.array([-axis[1],axis[0]])
    points=np.vstack([b.poses for b in route])
    if np.max(abs(wrap(points[:,2]-yaw)))>.001 or np.max(abs((points[:,:2]-goal[:2])@transverse))>.001:
        return False
    delta=goal[:2]-pose[:2]
    return (abs(delta@transverse)<m.cfg["goal_tolerance_m"] and
            0.<=delta@axis<=(goal[:2]-first.poses[0,:2])@axis)


def replay_geometry(path,robot,visit,pending):
    """Load only the accepted spatial sweep. Contact state, CBS reservations and times stay live."""
    saved=json.loads(Path(path).read_text())
    task=[leg for leg in saved["legs"] if leg["robot"]==NAMES[robot]][visit]
    index=next(j for j,g in enumerate(saved["plans"]) if g["epoch"]==task["first_command"]["epoch"])
    grant=saved["plans"][index]
    if grant["itinerary"][robot]!=list(pending) or task["dock"]!=pending[-1]:
        raise ValueError("성공본 저장 경로와 실제 작업 순서 불일치")
    blocks=[Block(np.asarray(b["poses"],float),b["gear"],b["tracking_m"],b["interpolation_bound_m"],
                  b["stop"],tuple(map(tuple,b["cells"])),tuple(b["reference_edge"]),vertex_stop=b["vertex_stop"])
            for b in grant["blocks"][robot]]
    if [b.arrival for b in blocks if b.arrival]!=list(pending):
        raise ValueError("성공본 원본 공간 경로 누락")
    return index,blocks


class SweptCoordinator(Coordinator):
    continuous=True

    def __init__(self,m):
        super().__init__(m)
        self.visits=[[],[]]
        self.indices=[0,0]
        self.failures=0
        self.blocks=None
        self.preview=None
        # Independent of the remaining follower cursor, including while held.
        self.display_paths=[[],[]]
        self.display_targets=[None,None]
        self.preview_booking=None
        self.handoff_stage=None
        self.deferred_routes={}
        self.recovery_sites=[[],[]]
        self.tracking_recheck={}
        self.measured_rates=[{},{}]
        self.current_edges=[None,None]
        self.current_cmd=ZERO
        self.pivot_refs=[None,None]
        self.finished=[False,False]
        self.hulls=[None,None]
        self.live_jobs=bool(CFG.get("corridor_passages")) and os.getenv("PACKING_TRIAL","all")=="all"
        self.targets=[None,None]
        self.lease_cache={}
        self.rolling=None

    def stop(self,now,reason,actor=None):
        if self.plan is not None:
            self.event(now,reason)
            self.replans+=1
        self.plan=None
        self.rolling=None
        self.current_cmd=ZERO
        self.revision+=1
        self.states=[reason,reason]
        self.last_stop_actor=actor
        return ZERO

    def log_feedback(self,now,i,event,**fields):
        row=dict(t=now,robot=NAMES[i],revision=len(self.history),block=self.indices[i],event=event,**fields)
        with (self.m.run/"trajectory_feedback.jsonl").open("a") as out:
            print(json.dumps(row,ensure_ascii=False),file=out)

    def shape_signature(self):
        digest=hashlib.sha256()
        for i in (0,1):
            for vertices in self.m.navigation_parts[i]:
                digest.update(np.asarray(vertices.shape,dtype=np.int64).tobytes())
                digest.update(np.ascontiguousarray(vertices).tobytes())
        return digest.digest()

    def prepare_booking(self):
        if self.live_jobs:
            self.preview_booking=(self.shape_signature(),reserve(self.m,self.preview))

    def issue(self,now,poses):
        m=self.m
        blocks=[]
        started=time.monotonic()
        def checkpoint(event,**fields):
            if not self.live_jobs: return
            row=dict(request_revision=self.revision,targets=self.targets,event=event,
                     elapsed_wall_s=time.monotonic()-started,**fields)
            with (m.run/"planning_progress.jsonl").open("a") as out:
                print(json.dumps(row,ensure_ascii=False),file=out)
        checkpoint("START")
        seed=None
        replay_path=os.environ.get("PACKING_REPLAY_PLAN")
        sequence_by_robot=([[target] if target and i not in m.holds else [] for i,target in enumerate(self.targets)]
                           if self.live_jobs else DOCK_SEQUENCE)
        if replay_path and not self.history and not self.live_jobs:
            saved=json.loads(Path(replay_path).read_text())
            seed=saved["plans"][0]
            if (seed.get("motion_model")!="swept_cardinal_corridor" or
                    list(map(list,DOCK_SEQUENCE))!=seed["itinerary"]):
                raise ValueError("재현 입력의 임무와 궤적 모델 확인 실패")
        use_vertices=self.live_jobs and vertex_route.enabled()
        archived_routes={}
        adopted_preview=[]
        retained=[]
        rejoined={}
        for i,sequence in enumerate(sequence_by_robot):
            env=m.envelopes
            self.hulls[i]=env.padded_hull(i,env.cargo[i],0.)[0]
            pending=sequence if self.live_jobs else sequence[len(self.visits[i]):]
            prior=(self.blocks[i][self.indices[i]:]+self.deferred_routes.get(i,[]) if self.blocks else [])
            compatible=bool(prior and [b.arrival for b in prior if b.arrival]==list(pending))
            if self.live_jobs: self.finished[i]=not pending
            route=None
            source=None
            if replay_path and use_vertices and pending and not compatible:
                source,route=replay_geometry(replay_path,i,len(self.visits[i]),pending)
            elif seed:
                route=[Block(np.asarray(row["poses"]),row["gear"],row["tracking_m"],
                             row["interpolation_bound_m"],row["stop"],tuple(map(tuple,row["cells"]))) for row in seed["blocks"][i]]
                if [b.arrival for b in route if b.arrival]!=list(pending):
                    raise ValueError("저장 도크 순서 불일치")
            elif (self.preview and (not self.history or
                    (i==1 and self.live_jobs and EXACT and list(pending)==["jackal_direct"] and
                     not any("jackal_direct" in grant["itinerary"][1] for grant in self.history))) and
                    [b.arrival for b in self.preview[i] if b.arrival]==list(pending)):
                route=self.preview[i]
            elif (compatible and pending and prior and
                  (use_vertices or i!=getattr(self,"last_stop_actor",None) or on_final_dock_line(m,prior,poses[i]))):
                route=prior
            if route:
                err,j=body_error(route[0],poses[i],self.hulls[i])
                valid=err<=route[0].tracking
                if valid:
                    for k,b in enumerate(route):
                        static_ok=env.arc_clear(i,b.poses[:,:2],b.poses[:,2],0.,.032,env.cargo[i],b.tracking+b.margin)
                        if not static_ok and source is not None:
                            # The same measured grasp can change the projected load by a millimetre.
                            # Preserve this edge first, using the unmodified planner's tracking
                            # certificate. Only a *smaller* tracking error can be permitted.
                            from swept_route import Motion,RouteSearch
                            from swept_schedule import certify_tracking
                            from dataclasses import replace
                            lane=RouteSearch(m,i,route[0].poses[0],route[-1].poses[-1])
                            narrow=replace(b,tracking=min(b.tracking,.012))
                            if lane.safe(Motion(b.poses,b.cells,b.gear,narrow.tracking,0.,b.margin)):
                                tolerance=certify_tracking(lane,narrow,b.tracking)
                                if tolerance<=b.tracking and (k or err<=tolerance):
                                    route[k]=replace(b,tracking=tolerance)
                                    static_ok=env.arc_clear(i,b.poses[:,:2],b.poses[:,2],0.,.032,
                                                            env.cargo[i],tolerance+b.margin)
                                    checkpoint("RECERTIFY_SAME_EDGE",robot=NAMES[i],block=k,
                                               before_m=b.tracking,tracking_m=tolerance)
                        if not static_ok or not all(env.observed_clear(i,q,q) for q in b.poses):
                            valid=False
                            break
                from_preview=bool(self.preview and route is self.preview[i])
                if source is not None:
                    checkpoint("APPROVED_ROUTE",robot=NAMES[i],source_revision=source+1,
                               error_m=float(err),accepted=bool(valid))
                    if valid: archived_routes[NAMES[i]]=source+1
                if valid and source is None and not seed and self.history and not from_preview:
                    first=route[0]
                    remainder=first.poses[min(j,len(first.poses)-2):]
                    from dataclasses import replace
                    route=[replace(first,poses=remainder,
                                   cells=tuple(crossed_cells(m.navigation_grid,remainder)) if use_vertices else first.cells),
                           *route[1:]]
                    retained.append(i)
                if not valid:
                    if seed: raise ValueError("저장 궤적이 현재 실측 외곽·환경과 불일치")
                    route=None
            if route is None and pending and compatible and self.history and use_vertices:
                route,skip=vertex_route.renew(m,i,poses[i],prior,self.hulls[i],pending[0])
                rejoined[NAMES[i]]=self.indices[i]+skip
                checkpoint("RECHECK_VERTEX",robot=NAMES[i],measured_pose=poses[i],
                           first_pose=route[0].poses[0].tolist(),tracking=route[0].tracking)
            if route is None and pending and compatible and self.history and not use_vertices:
                fixed=bool(EXACT and self.live_jobs and self.targets[i] in EXACT["trip_revisions"][i])
                prefix=prior
                if fixed:
                    # A recorded edge spans many short braking reservations. Search
                    # the rest of that same edge, keeping its gear and its successor.
                    limit=next((j for j,b in enumerate(prior)
                                if b.reference!=prior[0].reference or b.gear!=prior[0].gear),len(prior))
                    prefix=prior[:limit]
                joined=reconnect(m,i,poses[i],prefix,fixed_gear=fixed)
                if fixed:
                    if joined is None and (not self.rolling or i!=self.rolling[0]):
                        joined=stopped_rejoin(m,i,poses[i],prefix)
                        if joined is not None:
                            checkpoint("STOPPED_EDGE_REJOIN",robot=NAMES[i],measured_pose=poses[i],
                                       original_edge=prior[0].reference,through_block=self.indices[i]+joined[1])
                    if joined is None:
                        from swept_schedule import measured_seam,stopped_corner
                        joined=None
                        if not self.rolling or i!=self.rolling[0]:
                            joined=(measured_seam(m,i,poses[i],prior) or
                                    stopped_corner(m,i,poses[i],prior))
                        if joined is None:
                            raise ValueError(f"reference {self.targets[i]} 구간 {prior[0].reference} 복귀 실패 · "
                                             f"실측 {poses[i]} · 남은 동일 구간 예약 {len(prefix)}개")
                        checkpoint("STOPPED_CORNER_REJOIN",robot=NAMES[i],measured_pose=poses[i],
                                   original_edge=prior[0].reference,outgoing_edge=prior[joined[1]].reference,
                                   through_block=self.indices[i]+joined[1])
                    else:
                        head,skip=joined
                        for block in head: block.reference=prior[0].reference
                        joined=(head+prior[len(prefix):],skip)
                if joined is not None:
                    route,skip=joined
                    if any(not env.arc_clear(i,b.poses[:,:2],b.poses[:,2],0.,.032,env.cargo[i],b.tracking+b.margin)
                           or any(not env.observed_clear(i,q,q) for q in b.poses) for b in route): route=None
                    else: rejoined[NAMES[i]]=self.indices[i]+skip
            if route is None and pending and compatible and self.history and not use_vertices:
                previous=prior
                cut=next((j+1 for j,b in enumerate(previous) if b.arrival==pending[0]),None)
                if cut is not None:
                    suffix=previous[cut:]
                    if all(env.observed_clear(i,q,q) for b in suffix for q in b.poses):
                        route=build_blocks(m,i,poses[i],pending[:1])+suffix
            if route is None:
                route=(build_blocks(m,i,poses[i],pending) if pending else
                       [Block(np.asarray([poses[i],poses[i]]),0,.032,0.,cells=(tuple(map(int,m.navigation_grid.indices(poses[i][:2]))),))])
            adopted_preview.append(bool(self.preview and route is self.preview[i]))
            blocks.append(booked_curve_speeds(m,i,route))
            checkpoint("SPATIAL_ROUTE",robot=NAMES[i],blocks=len(route))
        if use_vertices:
            self.display_paths=list(self.display_paths)
            self.display_targets=list(self.display_targets)
            for i,requested in enumerate(sequence_by_robot):
                if not requested:continue
                target=requested[-1]
                previous=self.display_paths[i] if self.display_targets[i]==target else []
                self.display_paths[i]=vertex_route.vertices_join(previous,blocks[i])
                self.display_targets[i]=target
        from swept_schedule import handoff_reservation
        staged=handoff_reservation(m,blocks,sequence_by_robot) if self.live_jobs and any(sequence_by_robot) else None
        self.handoff_stage=None
        self.deferred_routes={}
        if staged:
            full=blocks
            blocks,booking,self.handoff_stage=staged
            i=self.handoff_stage["robot"]
            self.deferred_routes[i]=full[i][-self.handoff_stage["remaining_blocks"]:]
        elif not EXACT and self.live_jobs and all(sequence_by_robot) and not all(adopted_preview):
            from swept_schedule import passing_routes
            blocks=passing_routes(m,blocks,poses,sequence_by_robot)
        if staged:
            schedule,gates,nodes=booking
        elif self.preview_booking and all(adopted_preview) and self.preview_booking[0]==self.shape_signature():
            schedule,gates,nodes=self.preview_booking[1]
        else:
            schedule,gates,nodes=reserve(m,blocks)
            # A folded wrist changes the bounding rectangle at table1. Recheck
            # both moving and held bodies before accepting a rectangular gate.
            if (self.live_jobs and not seed and
                    sequence_by_robot==[["husky_table1"],["jackal_direct"]]
                    and any(any(g) for g in gates)
                    and len(getattr(m,"navigation_parts",{}))==2):
                from swept_schedule import clash_matrix
                coarse=[max(g,default=0) for g in gates]
                matrix=clash_matrix(m,blocks)
                schedule,gates,nodes=reserve(m,blocks,matrix)
                print("CBS measured solids",sequence_by_robot,"bounding",coarse,
                      "measured",[max(g,default=0) for g in gates],flush=True)
        if seed and (schedule!=seed["schedule"] or any(
                gates[i]!=[r["wait_for_peer_blocks"] for r in seed["blocks"][i]] for i in range(2))):
            raise ValueError("저장된 시간 예약과 현재 점유 예약 불일치")
        checkpoint("BOOKED",blocks=list(map(len,blocks)),nodes=nodes)
        self.reference_seconds=[[travel_seconds(m,i,b) for b in route] for i,route in enumerate(blocks)]
        durations=[[t*self.measured_rates[i].get(b.gear,1.) for b,t in zip(route,row)]
                   for i,(route,row) in enumerate(zip(blocks,self.reference_seconds))]
        self.windows,self.scales=profile(blocks,schedule,gates,durations,now)
        self.updated_clock=now
        self.blocks,self.gates=blocks,gates
        self.indices=[len(bs) if done else 0 for bs,done in zip(blocks,self.finished)]
        self.entered=[None,None]
        self.start_slots=[[row.index(k+1)-1 for k in range(len(route))] for row,route in zip(schedule,blocks)]
        self.epoch=now
        self.slot=0
        self.times=now+.35*np.arange(max(map(len,schedule)))
        self.durations=list(np.diff(self.times))
        self.full_paths=[[list(map(float,p)) for b in route for p in b.poses[1:]] for route in blocks]
        for i in range(2): self.full_paths[i].insert(0,blocks[i][0].poses[0].tolist())
        rows=[[dict(poses=b.poses.tolist(),gear=b.gear,tracking_m=b.tracking,
                    vertex_stop=b.vertex_stop,interpolation_bound_m=b.margin,cells=b.cells,planned_interval=self.windows[i][j],speed_scale=self.scales[i][j],curve_limit_m_s=min(b.speed_limit,m.geometry[i]["linear_limit_m_s"]),stop=b.arrival,reference_edge=b.reference,wait_for_peer_blocks=gates[i][j])
               for j,b in enumerate(route)] for i,route in enumerate(blocks)]
        swept_cells=[crossed_cells(m.navigation_grid,np.array(path)) for path in self.full_paths]
        cells=[merge([b.cells for b in route]) for route in blocks]
        if not all(cells): raise ValueError("예측 통로에서 격자 꼭짓점의 대각선 통과 발견")
        grant=dict(planner="mapf.planner.cbs",low_level="mapf.planner.low_level",motion_model="swept_cardinal_corridor",epoch=now,times=self.times.tolist(),
                   nodes=nodes,travel_axle_m=list(m.envelopes.pivots),paths=self.full_paths,grid_paths=cells,swept_cells=swept_cells,
                   grid_corners=[corners(path) for path in cells],blocks=rows,schedule=schedule,
                   itinerary=sequence_by_robot,saved_visits=self.visits[0][:]+self.visits[1][:])
        if getattr(m,"reference_distance",None):
            from itertools import groupby
            grant["reference_run"]=m.reference_run
            grant["passage_sources"]=[]
            for i,path in enumerate(cells):
                sections=[]
                for reused,group in groupby(enumerate(zip(path,path[1:])),lambda e:frozenset(e[1]) in m.reference_edges[i]):
                    steps=list(group)
                    sections.append(dict(source="reference" if reused else "current_cbs",
                                         first_cell_index=steps[0][0],last_cell_index=steps[-1][0]+1))
                grant["passage_sources"].append(sections)
            grant["reference_cells"]=[[list(cell) for cell in path if m.reference_distance[i][cell[1],cell[0]]==0]
                                       for i,path in enumerate(cells)]
        if use_vertices:
            grant.update(geometry="stop_turn",display_paths=self.display_paths,
                         display_targets=self.display_targets,
                         corridor_revisions=[EXACT["trip_revisions"][i].get(s[-1],[]) if s else []
                                             for i,s in enumerate(sequence_by_robot)])
        grant["handoff_stage"]=self.handoff_stage
        grant["used_initial_geometry"]=adopted_preview
        grant["approved_spatial_revisions"]=archived_routes
        grant.update(retained_robots=retained,rejoined_at_previous_block=rejoined,measured_starts=poses)
        if self.live_jobs:
            grant["shape_files"]=list(m.shape_files)
            grant["workspace"]=[None if r is None else np.asarray(r).tolist() for r in m.envelopes.workspace]
            grant["station_workspace"]=None if m.envelopes.station_work is None else np.asarray(m.envelopes.station_work).tolist()
        if seed: grant["replay_plan_index"]=0
        self.history.append(grant)
        self.block_cells=[[b.cells for b in route] for route in blocks]
        self.states=["MOVING","MOVING"]
        self.refresh_paths()
        self.event(now,f"SWEPT_CBS {len(self.history)} cells={list(map(len,cells))} nodes={nodes}")

    def straight_command(self,i,k,pose,limits):
        # Aim the reference wheel follower down the contiguous booked straight.
        # Cell crossings still release separately against the measured peer.
        route=self.blocks[i]
        block=route[k]
        yaw=block.poses[0,2]
        end=k
        for j in range(k,len(route)):
            b=route[j]
            if b.gear!=block.gear or self.indices[1-i]<self.gates[i][j] or np.max(abs(wrap(b.poses[:,2]-yaw)))>.001: break
            end=j
            if b.arrival: break
        if end==k or math.dist(block.poses[0,:2],route[end].poses[-1,:2])<.12: return None
        a,z=block.poses[0],route[end].poses[-1]
        if abs(-(z[0]-a[0])*math.sin(yaw)+(z[1]-a[1])*math.cos(yaw))>.001: return None
        key=(self.epoch,end,block.gear)
        head_budget=self.line_heading_budget(i,pose,a,block)
        cmd,_,_=self.followers[i].command(key,a,z,pose,limits,self.m.cfg["goal_tolerance_m"],
                 self.m.cfg["yaw_tolerance_rad"],self.m.envelopes.pivots[i],packing=True,through=True,bearing_limit=head_budget)
        return cmd if cmd[0]*block.gear>0 else None

    def line_heading_budget(self,i,pose,reference,block):
        # Heading corrections rotate the loaded outer vertices about base_link.
        # Allocate only the unspent width of this straight's tracking envelope.
        yaw=reference[2]
        cross=abs(-(pose[0]-reference[0])*math.sin(yaw)+(pose[1]-reference[1])*math.cos(yaw))
        radius=max(np.linalg.norm(self.hulls[i],axis=1))
        return max(0.,block.tracking-cross)*.8/radius

    def update_timing(self,now):
        if now-self.updated_clock<3. or any(k>=len(r) for k,r in zip(self.indices,self.blocks)): return
        self.updated_clock=now
        at=self.indices
        remaining=[route[k:] for k,route in zip(at,self.blocks)]
        gates=[[max(0,g-at[1-i]) for g in self.gates[i][at[i]:]] for i in range(2)]
        # Re-time the same checked precedence graph from the two independently
        # observed positions. Only the as-yet unentered portions change speed.
        progress=[0,0]
        ends=list(map(len,remaining))
        rows=[[0],[0]]
        while progress!=ends:
            inc=[k<n and progress[1-i]>=gates[i][k] for i,(k,n) in enumerate(zip(progress,ends))]
            if not any(inc): raise ValueError("CBS 시간 갱신 중 순환 예약")
            for i,advance in enumerate(inc):
                progress[i]+=int(advance)
                rows[i].append(progress[i])
        durations=[[self.reference_seconds[i][at[i]+j]*self.measured_rates[i].get(b.gear,1.)
                    for j,b in enumerate(route)] for i,route in enumerate(remaining)]
        windows,scales=profile(remaining,rows,gates,durations,now)
        for i,k in enumerate(at):
            self.windows[i][k+1:]=windows[i][1:]
            self.scales[i][k+1:]=scales[i][1:]
        with (self.m.run/"reservation_timing.jsonl").open("a") as out:
            row=dict(time=now,revision=len(self.history),indices=at,intervals=windows,
                     scales=[a.tolist() for a in scales],measured_rates=self.measured_rates)
            print(json.dumps(row),file=out)

    def refresh_paths(self):
        self.plan=[]
        for i,route in enumerate(self.blocks):
            k=self.indices[i]
            cells=[]
            for segment in self.block_cells[i][k:]:
                for cell in segment:
                    if not cells or cell!=cells[-1]: cells.append(cell)
            if not cells: cells=self.block_cells[i][-1][-1:]
            if EXACT and self.live_jobs and route:
                if vertex_route.enabled():
                    remaining=route[k:]+self.deferred_routes.get(i,[])
                    self.plan.append(vertex_route.vertices(remaining) if remaining else
                                     [route[-1].poses[-1].tolist()])
                    continue
                archive=next((b.reference for b in route[min(k,len(route)-1):] if b.reference),None)
                if archive:
                    # Preserve the original publisher's XY, heading and repeated
                    # wait vertices. The measured trail remains a separate topic.
                    from archive_drive import display_reference
                    self.plan.append(display_reference(self.m,i,route[min(k,len(route)-1):]+self.deferred_routes.get(i,[])))
                    continue
            points=self.m.navigation_grid.centers(corners(cells))
            self.plan.append([[float(x),float(y),0.] for x,y in points])

    def fault(self,now,i,reason,pose,**info):
        self.log_feedback(now,i,reason,pose=pose,**info)
        self.failures+=1
        trip=(self.targets[i],len(self.visits[i]))
        # Count revisits even when two unsuccessful corrections alternate.
        # A completed dock starts a fresh trip with its own recovery record.
        sites=[site for site in self.recovery_sites[i] if site[0]==trip][-12:]
        repetitions=1+sum(old_reason==reason and math.dist(point[:2],pose[:2])<.02
                             and abs(wrap(point[2]-pose[2]))<.05
                          for _,old_reason,point in sites)
        self.recovery_sites[i]=[*sites,(trip,reason,tuple(pose))]
        if repetitions>=3:
            raise ValueError(f"{NAMES[i]} 같은 자세에서 복구 3회 실패 · {reason} {info}")
        if (reason=="SWEEP_TRACK_DEVIATION" and self.live_jobs and
                self.continue_peer(now,self.current_poses,i)):
            self.current_cmd=ZERO
            self.replans+=1
            self.states[i]="REBOOKING_MEASURED_SWEEP"
            self.current_edges[i]=[list(pose)]*2
            return ZERO
        return self.stop(now,reason,i)

    def continue_peer(self,now,poses,changed):
        """Keep a certified moving prefix while CBS prepares its successor."""
        peer=1-changed
        if (not self.plan or self.rolling or self.pending or self.finished[peer] or
                peer in self.m.holds or not self.targets[peer] or not self.blocks):
            return False
        from swept_schedule import broad_matrix
        start=self.indices[peer]
        route=self.blocks[peer]
        # The old grant protects every prefix edge. Check it against the
        # newly measured payload on the stopped requesting robot as well.
        if start>=len(route)-1: return False
        edge=route[start]
        if edge.arrival or self.gates[peer][start]>self.indices[changed] or self.block_lease(peer,start):
            return False
        fixed=np.array([poses[changed],poses[changed]])
        cell=tuple(map(int,self.m.navigation_grid.indices(fixed[0,:2])))
        pair=[None,None]
        pair[changed]=[Block(fixed,0,.032,0.,cells=(cell,))]
        # Recheck the old lease against the newly measured parked payload.
        # Its protected prefix may advance as far as the next true vertex
        # without making the waiting actor or the moving actor share a stop.
        cut=start+1
        if "vertex" in edge.reference:
            while (cut<len(route)-1 and route[cut].reference==edge.reference
                   and self.gates[peer][cut]<=self.indices[changed] and not self.block_lease(peer,cut)):
                cut+=1
        pair[peer]=route[start:cut]
        occupied=broad_matrix(self.m,pair)[int(peer==0),int(peer==1)]
        blocked=np.flatnonzero(occupied[:,0] if peer==0 else occupied[0])
        if len(blocked):cut=start+int(blocked[0])
        if cut<=start:return False
        self.rolling_origin=start+1
        self.revision+=1
        self.last_stop_actor=changed
        self.rolling=(peer,cut,tuple(poses[changed]))
        self.event(now,f"CONTINUE_RESERVED_PREFIX {NAMES[peer]} {start}:{cut}")
        return True

    def dispatch(self,now,poses):
        """Only geometry and CBS run in the worker. PhysX keeps servicing the arms."""
        m=self.m
        signature=(self.revision,tuple(self.targets),tuple(sorted(m.holds)),tuple(m.shape_files),
                   self.workspace_key(),frozenset(m.dynamic))
        if self.pending is None:
            if self.pool is None: self.pool=ThreadPoolExecutor(1,thread_name_prefix="path_conflicts")
            worker=copy.copy(self)
            isolated=copy.copy(m)
            worker.m=isolated
            isolated.envelopes=copy.copy(m.envelopes)
            isolated.envelopes.m=isolated
            isolated.search_cancelled=lambda: self.revision!=signature[0]
            isolated.clear_for=isolated.envelopes.clear
            isolated.packing_step=isolated.envelopes.step
            for key in ("holds","dynamic","navigation_parts","shape_files"):
                setattr(isolated,key,copy.copy(getattr(m,key)))
            isolated.carton_egress=dict(getattr(m,"carton_egress",{}))
            for key in ("cargo","workspace","station_work","loaded_hulls","transit_hulls","table_sections","terminal_shapes"):
                setattr(isolated.envelopes,key,copy.copy(getattr(m.envelopes,key)))
            for key in ("targets","visits","history","events","hulls","finished","indices","measured_rates"):
                setattr(worker,key,copy.copy(getattr(self,key)))
            # Arm leases are temporary resources. Book spatial and peer sweeps
            # first, then gate each affected movement on the current lease.
            isolated.envelopes.workspace=[None,None]
            isolated.envelopes.station_work=None
            start=[tuple(p) for p in poses]
            if self.rolling:
                peer,cut,_=self.rolling
                if self.indices[peer]>=self.rolling_origin:
                    self.rolling_origin=min(cut,self.indices[peer]+1)
                origin=self.rolling_origin
                start[peer]=tuple(self.blocks[peer][origin].poses[0])
                worker.indices[peer]=origin
            self.pending=(self.pool.submit(worker.issue,0.,start),signature,worker)
            self.states=["WORKSPACE_RESERVED" if i in m.holds else "PLANNING" for i in (0,1)]
            return False
        from control_clock import booking_due
        future,requested,worker=self.pending
        if not booking_due(len(self.history),now):
            return False
        # 같은 물리 시각에 계획을 확인한다. 계산이 늦으면 물리 시계도 기다린다.
        future.exception()
        if self.rolling:
            peer,cut,_=self.rolling
            if self.indices[peer]<self.rolling_origin:return False
            if not future.done() and self.indices[peer]>=cut:
                self.states[peer]="WAITING_CBS_AT_FRONTIER"
                return False
            if not future.done():return False
        elif not future.done():
            return False
        self.pending=None
        if requested[:4]!=signature[:4]: return False
        if future.exception() is not None and requested!=signature: return False
        future.result()
        if requested[5]!=signature[5]:
            return False
        grant=worker.history[-1]
        grant["workspace"]=[None if r is None else np.asarray(r).tolist() for r in m.envelopes.workspace]
        station=m.envelopes.station_work
        grant["station_workspace"]=None if station is None else np.asarray(station).tolist()
        grant["arm_reservation"]="live_block_and_braking_gate"
        if self.rolling:
            peer,cut,_=self.rolling
            advance=self.indices[peer]-self.rolling_origin
            if advance:
                if advance>=len(worker.blocks[peer]):return False
                origin=self.rolling_origin
                for j,b in enumerate(worker.blocks[peer][:advance+1]):
                    prior=self.blocks[peer][origin+j]
                    if (worker.gates[peer][j] or b.reference!=prior.reference or
                            b.gear!=prior.gear or not np.array_equal(b.poses,prior.poses)):return False
                worker.indices[peer]=advance
                grant["continued_prefix"]=dict(robot=peer,blocks=advance,previous_revision=len(self.history))
                # PhysX has already traversed these blocks under the previous
                # grant. Retain their estimated time span and anchor the remaining
                # intervals at dispatch. Dependency gates still require the live
                # index, so an earlier forecast can never release the peer.
                elapsed=worker.windows[peer][advance][0]
                worker.windows[peer]=[(x-elapsed,y-elapsed) for x,y in worker.windows[peer]]
                worker.refresh_paths()
        for i,route in enumerate(worker.blocks):
            b=route[min(worker.indices[i],len(route)-1)]
            if body_error(b,poses[i],worker.hulls[i])[0]>b.tracking:return False
        for key in ("blocks","indices","finished","handoff_stage","deferred_routes","gates","hulls","entered","start_slots","times","durations",
                    "scales","reference_seconds","full_paths","block_cells","states","plan","slot",
                    "display_paths","display_targets"):
            setattr(self,key,getattr(worker,key))
        self.rolling=None
        self.lease_cache.clear()
        self.times=self.times+now
        self.updated_clock=self.epoch=now
        self.windows=[[(a+now,b+now) for a,b in row] for row in worker.windows]
        grant=worker.history[-1]
        grant.update(epoch=now,times=self.times.tolist())
        for rows,intervals in zip(grant["blocks"],self.windows):
            for row,span in zip(rows,intervals): row["planned_interval"]=span
        self.history.append(grant)
        self.event(now,f"SWEPT_CBS {len(self.history)} nodes={grant['nodes']}")
        return True

    def lease_owner(self,i,poses,tracking):
        env=self.m.envelopes
        regions=(("ur5e",env.station_work),(NAMES[1-i],env.workspace[1-i]))
        if all(r is None for _,r in regions): return None
        p=np.asarray(poses)
        c,s=np.cos(p[:,2]),np.sin(p[:,2])
        rot=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        xy=self.hulls[i]@rot+p[:,None,:2]
        from footprint import PEER_PADDING_M
        low=xy.min(axis=1)-tracking-PEER_PADDING_M
        high=xy.max(axis=1)+tracking+PEER_PADDING_M
        for name,r in regions:
            if r is not None and np.any(np.all((low<=r[1])&(high>=r[0]),axis=1)):
                return name
        return None

    def block_lease(self,i,k):
        key=(i,k,self.workspace_key())
        if key not in self.lease_cache:
            b=self.blocks[i][k]
            self.lease_cache[key]=self.lease_owner(i,b.poses,b.tracking+b.margin)
        return self.lease_cache[key]

    def booking_ready(self):
        from control_clock import booking_due
        return booking_due(len(self.history),self.control_time)

    def vertex_control(self,i,k,pose):
        """Look only as far as the current primitive or the first closed gate."""
        from local_geometry import SERVICE_DECEL
        route=self.blocks[i]
        b=route[k]
        last=k
        # A delayed reservation can only shorten the braking horizon. It
        # cannot authorise steering toward a future heading.
        for n in range(k+1,len(route)):
            nxt=route[n]
            if (nxt.reference!=b.reference or self.indices[1-i]<self.gates[i][n]
                    or self.block_lease(i,n)):break
            if self.rolling and n>=self.rolling[1] and (
                    self.pending is None or not self.booking_ready()):break
            last=n
        end=b.poses[-1]
        z=route[last].poses[-1]
        stop=k==last
        limits=(b.speed_limit*self.scales[i][k],.62*self.m.turn_speed(i))
        if b.gear:
            ux,uy=math.cos(end[2]),math.sin(end[2])
            progress=b.gear*((end[0]-pose[0])*ux+(end[1]-pose[1])*uy)
            lateral=-(pose[0]-end[0])*uy+(pose[1]-end[1])*ux
            budget=self.line_heading_budget(i,pose,end,b)
            self.pivot_refs[i]=None
            turn_error=0.
            reached=progress<=(.0018 if stop else .002)
        else:
            self.pivot_refs[i]=end[:2]
            budget=0.
            sign=math.copysign(1.,wrap(end[2]-b.poses[0,2]))
            progress=sign*wrap(end[2]-pose[2])
            turn_error=wrap(end[2]-pose[2])+wrap(z[2]-end[2])
            lateral=math.dist(pose[:2],end[:2])
            reached=abs(progress)<=.006 if stop else progress<=.006
        cmd=self.followers[i].vertex_command(pose,z,b.gear,limits,SERVICE_DECEL[i],budget,turn_error)
        return stop,reached,cmd,float(lateral)

    def step(self,now,poses,scans):
        self.current_poses=poses
        self.control_time=now
        if not all(s is not None and -.005<=now-s[0]<self.m.cfg["sensor_timeout_s"] for s in scans):
            return self.stop(now,"STALE_SCAN_OR_TF")
        if not all(np.isfinite(p).all() for p in poses): return self.stop(now,"INVALID_POSE")
        self.update_scans(now,scans,poses)
        if measured_clash(self.m,poses): return self.stop(now,"SEPARATION_STOP")
        if self.tracking_recheck:
            # A revoked sweep must never be resumed from a single good reading.
            # Brake while observing the body, then book from the measured stop.
            req=self.tracking_recheck
            i=req["robot"]
            old=self.blocks[i][req["block"]]
            err,j=body_error(old,poses[i],self.hulls[i])
            env=self.m.envelopes
            clear=bool(env.valid(i,*poses[i],.032,env.cargo[i],refine_pixels=True)
                       and env.observed_clear(i,poses[i],poses[i]))
            if not clear:
                self.tracking_recheck={}
                return self.stop(now,"MEASURED_CLEARANCE_STOP",i)
            v,side,w=self.m.measured_twists[i]
            if now-req["time"]<.05 or max(abs(v),abs(side),abs(w)*.25)>.012:
                return ZERO
            self.tracking_recheck={}
            return self.fault(now,i,"SWEEP_TRACK_DEVIATION",poses[i],tracking_m=old.tracking,
                  error_m=req["error"],stopped_error_m=err,persisted=bool(err>old.tracking),
                  clearance_checked=clear,reference=old.poses[j].tolist())
        if self.rolling:
            peer,cut,fixed=self.rolling
            if math.dist(poses[1-peer][:2],fixed[:2])>.012 or abs(wrap(poses[1-peer][2]-fixed[2]))>.025:
                return self.stop(now,"HELD_POSE_CHANGED")
            self.dispatch(now,poses)
            if self.rolling and self.indices[peer]>=cut and self.pending is None:
                return self.stop(now,"PREFIX_REJOIN_FROM_FEEDBACK")
        if self.plan is None:
            if max(max(abs(v),abs(side),abs(w)*.25) for v,side,w in self.m.measured_twists)>.012:
                return ZERO
            if self.live_jobs:
                first=[[target] if target and i not in self.m.holds else [] for i,target in enumerate(self.targets)]
                prepared=(not self.history and self.preview_booking and self.preview and
                          all([b.arrival for b in route if b.arrival]==seq for route,seq in zip(self.preview,first)) and
                          sum(map(len,self.preview))<=8 and self.pending is None and
                          all(body_error(route[0],pose,self.m.envelopes.padded_hull(i,self.m.envelopes.cargo[i],0.)[0])[0]<=route[0].tracking
                              for i,(route,pose) in enumerate(zip(self.preview,poses))))
                if prepared:
                    self.issue(now,poses)
                elif not self.dispatch(now,poses): return ZERO
            else: self.issue(now,poses)
        self.update_timing(now)
        commands=[]
        for i,pose in enumerate(poses):
            k=self.indices[i]
            route=self.blocks[i]
            if self.rolling and (i!=self.rolling[0] or k>=self.rolling[1]):
                commands.append((0.,0.));self.current_edges[i]=None
                continue
            if self.finished[i] or k>=len(route):
                commands.append((0.,0.));self.current_edges[i]=None
                continue
            b=route[k]
            if self.indices[1-i]<self.gates[i][k]:
                self.states[i]="WAITING_RESERVED"
                self.current_edges[i]=[b.poses[0].tolist()]*2
                commands.append((0.,0.))
                continue
            owner=self.block_lease(i,k) if self.live_jobs else None
            if owner:
                self.states[i]="WAITING_WORKSPACE "+owner
                self.current_edges[i]=[pose,pose]
                commands.append((0.,0.))
                continue
            if self.entered[i] is None:
                self.entered[i]=now
                self.log_feedback(now,i,"ENTER",planned_start=self.windows[i][k][0],speed_scale=self.scales[i][k],
                                  measured_peer_blocks=self.indices[1-i],gear=b.gear)
            err,j=body_error(b,pose,self.hulls[i])
            if err>b.tracking:
                if self.live_jobs and not self.rolling and err-b.tracking<=.003:
                    self.tracking_recheck=dict(time=now,robot=i,block=k,error=err)
                    self.log_feedback(now,i,"TRACKING_RECHECK_BRAKE",pose=pose,tracking_m=b.tracking,error_m=err)
                    self.current_cmd=ZERO
                    self.states[i]="VERIFY_STOPPED_SWEEP"
                    return ZERO
                return self.fault(now,i,"SWEEP_TRACK_DEVIATION",pose,tracking_m=b.tracking,error_m=err,reference=b.poses[j].tolist())
            p=b.poses
            end=p[-1]
            dist=math.dist(pose[:2],end[:2])
            yaw=float(wrap(end[2]-pose[2]))
            speed,side,w=self.m.measured_twists[i]
            next_b=route[k+1] if k+1<len(route) else None
            stop=bool(b.arrival or next_b is None or b.gear!=next_b.gear or
                      self.indices[1-i]<self.gates[i][k+1] or self.live_jobs and self.block_lease(i,k+1))
            if self.rolling and i==self.rolling[0] and k+1==self.rolling[1]:
                # Brake at the last held edge if its successor is still being searched.
                stop=stop or self.pending is None or not self.booking_ready()
            vertex="vertex" in b.reference
            if vertex:
                stop,reached,vertex_cmd,lateral=self.vertex_control(i,k,pose)
                if b.arrival:reached=reached and dist<self.m.cfg["goal_tolerance_m"] and abs(yaw)<self.m.cfg["yaw_tolerance_rad"]
            elif b.gear:
                along=b.gear*((end[0]-pose[0])*math.cos(end[2])+(end[1]-pose[1])*math.sin(end[2]))
                reached=(along<.012 if stop else along<.003)
            else:
                reached=abs(yaw)<.025
            if b.arrival and not vertex:
                reached=dist<self.m.cfg["goal_tolerance_m"] and abs(yaw)<self.m.cfg["yaw_tolerance_rad"]
            narrowing=bool(not vertex and b.gear and next_b and b.gear==next_b.gear and next_b.tracking<b.tracking)
            if narrowing and not stop:
                from local_geometry import SERVICE_DECEL
                coast=abs(speed)*(self.m.cfg["sensor_timeout_s"]+1/15)+speed**2/(2*SERVICE_DECEL[i])
                if (along<=coast+.003 and body_error(next_b,pose,self.hulls[i])[0]>next_b.tracking
                        and body_error(next_b,(*end[:2],pose[2]),self.hulls[i])[0]>next_b.tracking):
                    return self.fault(now,i,"SEAM_HEADING_REPLAN",pose,end=end.tolist(),
                                      longitudinal_m=along,next_tracking_m=next_b.tracking,yaw_error_rad=yaw)
            if reached and next_b is not None:
                reached=body_error(next_b,pose,self.hulls[i])[0]<=next_b.tracking
            self.current_edges[i]=[p[0].tolist(),end.tolist()]
            if vertex:
                settled=max(abs(speed),abs(side),abs(w)*.25)<=.006
                sample=dict(t=now,robot=NAMES[i],revision=len(self.history),block=k,ref=b.reference,
                            phase="straight" if b.gear else "pivot",gear=b.gear,pose=pose,
                            edge_error_m=err,tracking_m=b.tracking,lateral_m=lateral if b.gear else None,
                            pivot_drift_m=dist if not b.gear else None,heading_error_rad=yaw,
                            end_error_m=dist,twist=[speed,side,w],
                            vertex_reached=bool(reached and b.vertex_stop and settled))
                with (self.m.run/"tracking_metrics.jsonl").open("a") as out:
                    print(json.dumps(sample,separators=(",",":")),file=out)
                if not reached and now-self.entered[i]>6. and not any(vertex_cmd) and settled:
                    return self.fault(now,i,"VERTEX_SETTLE_REPLAN",pose,endpoint=end.tolist(),
                                      distance_m=dist,yaw_error_rad=yaw)
            if reached:
                if stop and max(abs(speed),abs(side),abs(w)*.25)>.006:
                    self.states[i]="BRAKING"
                    commands.append((0.,0.))
                    continue
                if b.arrival:
                    self.visits[i].append(dict(dock=b.arrival,time=now,pose=pose,target=end.tolist(),
                                               twist=[speed,side,w],position_error_m=dist,yaw_error_rad=yaw))
                self.log_feedback(now,i,"BLOCK_COMPLETE",pose=pose,tracking_m=b.tracking,error_m=err,
                                  arrival=b.arrival,gear=b.gear,entered=self.entered[i],
                                  planned_end=self.windows[i][k][1])
                ratio=(now-self.entered[i])*self.scales[i][k]/self.reference_seconds[i][k]
                if ratio>.15:
                    previous=self.measured_rates[i].get(b.gear,1.)
                    self.measured_rates[i][b.gear]=.85*previous+.15*float(np.clip(ratio,.5,3.))
                self.entered[i]=None
                self.indices[i]+=1
                staged=self.handoff_stage and self.handoff_stage["robot"]==i and self.indices[i]==len(route)
                if self.indices[i]==len(route): self.finished[i]=not staged
                if next_b is not None:
                    self.current_edges[i]=[next_b.poses[0].tolist(),next_b.poses[-1].tolist()]
                else: self.current_edges[i]=None
                self.refresh_paths()
                # Continue through an internal seam on the existing authorized
                # drive instead of braking for each raster crossing.
                cmd=(vertex_cmd if vertex else self.current_cmd[i]) if not stop and next_b is not None and self.indices[1-i]>=self.gates[i][k+1] else (0.,0.)
                self.states[i]="ARRIVED" if self.finished[i] else "WAITING_RESERVED" if staged else "MOVING"
                commands.append(cmd)
                continue
            if vertex:
                self.states[i]="MOVING" if b.gear else "TURNING"
                commands.append(vertex_cmd)
                continue
            if b.gear and stop and along<=.002 and now-self.entered[i]>1.5 and abs(speed)<.01:
                return self.fault(now,i,"TERMINAL_CONNECTOR_REPLAN",pose,end=end.tolist(),
                                  distance_m=dist,yaw_error_rad=yaw)
            if not b.gear:
                j=int(np.argmin(abs(wrap(p[:,2]-pose[2]))))
                self.pivot_refs[i]=p[j,:2]
                if "measured" in b.reference and len(p)>1:
                    k0=min(j,len(p)-2)
                    dh=wrap(p[k0+1,2]-p[k0,2])
                    if abs(dh)>1e-6:
                        heading=p[j,2]
                        axis=np.array([math.cos(heading),math.sin(heading)])
                        dxy=(p[k0+1,:2]-p[k0,:2])/dh
                        # Feed the measured turning arc to the wheel controller.
                        # The actuator uses longitudinal trim and differential torque.
                        self.pivot_refs[i]=(*p[j,:2],float(dxy@axis),float(dxy@[-axis[1],axis[0]]))
                turn=self.m.turn_speed(i)
                target=1.7*yaw if stop else math.copysign(.62*turn,yaw)
                cmd=(0.,float(np.clip(target,-turn,turn)))
                self.states[i]="TURNING"
            else:
                lever=self.m.envelopes.pivots[i]
                axle=p[:,:2]+lever*np.column_stack((np.cos(p[:,2]),np.sin(p[:,2])))
                true_axle=np.asarray(pose[:2])+lever*np.array([math.cos(pose[2]),math.sin(pose[2])])
                j=int(np.argmin(np.linalg.norm(axle-true_axle,axis=1)))
                ref=p[j]
                if len(p)>1:
                    z=min(j,len(p)-2)
                    ds=math.dist(axle[z],axle[z+1])
                    curvature=float(wrap(p[z+1,2]-p[z,2]))/max(ds,1.e-7)
                else: curvature=0.
                c,s=math.cos(ref[2]),math.sin(ref[2])
                diff=axle[j]-true_axle
                cross=-diff[0]*s+diff[1]*c
                angular=self.m.turn_speed(i)
                v=min(b.speed_limit,.70*self.m.geometry[i]["linear_limit_m_s"],.56*angular/max(abs(curvature),1.e-6))
                v*=self.scales[i][k]
                if stop: v=min(v,max(0.,1.4*along))
                yaw_err=float(wrap(ref[2]-pose[2]))
                # Close the loop on measured yaw before further longitudinal
                # progress would take the loaded arm outside its booking.
                budget=b.tracking/max(np.linalg.norm(self.hulls[i],axis=1))
                v*=max(.18,1.-abs(yaw_err)/max(budget,.02))
                # Through a seam, close lateral error over a physical lookahead;
                # centring only when the final 5 cm block is entered is too late.
                allowance=(self.line_heading_budget(i,pose,ref,b) if abs(curvature)<1.e-6 else .85*budget)
                if narrowing and not stop and along<=coast+next_b.tracking:
                    allowance=min(allowance,self.line_heading_budget(i,pose,end,next_b))
                if (i==0 and self.m.envelopes.carton_loads[i] and abs(curvature)>1.e-6
                        and yaw_err*b.gear*cross<0.):
                    # A lateral correction cannot spend the part of the booked
                    # heading allowance already consumed by the measured yaw lag.
                    allowance=max(0.,allowance-abs(yaw_err))
                correction=float(np.clip(math.atan2(cross,.17),-allowance,allowance))
                rolling=.5*(v+max(0.,b.gear*speed))
                omega=rolling*curvature+4.2*(yaw_err+b.gear*correction)
                cmd=(b.gear*v,float(np.clip(omega,-angular,angular)))
                if self.live_jobs and not stop and abs(curvature)<1.e-6:
                    straight=self.straight_command(i,k,pose,(v,angular))
                    if straight is not None: cmd=straight
                self.states[i]="MOVING"
            commands.append(cmd)
        # Test both the newly commanded coast and the measured coast: a skid
        # at a gear transition does not instantly disappear on a zero command.
        stops=[]
        bounds=[]
        from footprint import PEER_PADDING_M
        from swept_parts import intervals,clash
        for i,p in enumerate(poses):
            cmd=commands[i]
            env=self.m.envelopes
            speed,side,yaw_rate=self.m.measured_twists[i]
            path=[p]
            b=self.blocks[i][min(self.indices[i],len(self.blocks[i])-1)]
            if any(cmd) or max(abs(speed),abs(side),abs(yaw_rate)*.25)>.006:
                lever=env.pivots[i] if b.gear else 0.
                forward,yaw=cmd
                pivot=self.pivot_refs[i]
                if not b.gear and pivot is not None and len(pivot)==4:
                    lever=-pivot[3]
                    forward=pivot[2]*yaw
                requested=env.braking_path(i,p,forward,yaw,rolling_axle=lever)
                observed_lever=-side/yaw_rate if abs(yaw_rate)>.015 else lever
                measured=env.braking_path(i,p,speed,yaw_rate,rolling_axle=observed_lever)
                path=requested+measured
                if self.live_jobs and (owner:=self.lease_owner(i,path,b.tracking)):
                    self.states[i]="WAITING_WORKSPACE "+owner
                    commands[i]=(0.,0.)
                    path=measured
                if not all(env.valid(i,*q,.032,env.cargo[i],refine_pixels=True)
                           and env.observed_clear(i,q,q) for q in path):
                    return self.fault(now,i,"BRAKING_PATH_BLOCKED",p,command=cmd)
            poses_stop=np.asarray(path)
            stops.append(poses_stop)
            # Each 9-point curve is sampled separately. Do not interpolate
            # the jump from the end of one brake alternative to the other.
            spans=[poses_stop[j:j+9] for j in range(0,len(path),9)]
            radius=np.linalg.norm(self.hulls[i],axis=1).max()
            bound=max((float(np.max(np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1)+
                          radius*np.abs(np.diff(np.unwrap(q[:,2])))))/2 for q in spans if len(q)>1),default=0.)
            bounds.append((bound,radius+bound+PEER_PADDING_M))
        if any(any(cmd) for cmd in commands):
            delta=np.abs(stops[0][:,None,:2]-stops[1][None,:,:2]).max(axis=2).min()
            if delta<=bounds[0][1]+bounds[1][1] and clash(*(intervals(self.m.navigation_parts[i],stops[i],0.,bounds[i][0]) for i in (0,1))):
                return self.fault(now,0,"BRAKING_SWEEPS_OVERLAP",poses[0],peer=poses[1])
        self.current_cmd=commands
        return commands
