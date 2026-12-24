"""Wheel routes through the map-frame CBS vertices recorded in reference."""
import math

import numpy as np

from assets import EXACT
from dock_curve import curved, sample
from swept_route import Motion, crossed_cells


def accepted_path(m,robot,revision):
    """Preserve the archived plan and bind the changed short-face endpoints."""
    path=EXACT["plans"][revision-1]["paths"][robot]
    job=m.jobs["jackal_piper"]
    if robot==0 and revision==EXACT["trip_revisions"][0]["husky_final"][0] and "paired_handoff" in job:
        x,y,_=m.jobs["husky_panda"]["work_poses_map"]["husky_table1"]
        # Preserve every lead-in wait. Only the loaded exit now starts at
        # the handoff berth. Rejoin at the first original moving endpoint.
        path=list(path)
        origin=path[0]
        for k,q in enumerate(path):
            if q!=origin: break
            path[k]=[x,y,q[2]]
        return path
    if robot!=1 or "paired_handoff" not in job:
        return path
    trips=EXACT["trip_revisions"][robot]
    if revision==trips["jackal_direct"][-1]:
        index=-1
    elif revision==trips["jackal_final"][0]:
        index=0
    else:
        return path
    x,y,_=job["work_poses_map"]["jackal_direct"]
    path=list(path)
    path[index]=[x,y,path[index][2]]
    return path


def display_reference(m,i,blocks):
    """Include the adopted terminal connection with its incoming archive route."""
    refs=list(dict.fromkeys(b.reference[0] for b in blocks if b.reference))
    if not refs: return []
    path=accepted_path(m,i,refs[0])
    if i==1 and refs==EXACT["trip_revisions"][1]["jackal_direct"]:
        for rev in refs[1:]:
            suffix=accepted_path(m,i,rev)
            if path[-1]!=suffix[0]: raise ValueError("Jackal 예측 경로 연결 불연속")
            path=path+suffix[1:]
    return path


def rolling_headings(poses, gear, lever):
    """Keep the archived map XY, solving the current axle's no-side-slip equation."""
    xy=poses[:,:2]
    headings=np.array(poses[:,2])
    # Integrate in the stable direction. Each wheel-axle tangent must agree
    # with the yaw after adding the base-to-axle rotational velocity.
    backward=gear/lever>0
    segments=range(len(xy)-2,-1,-1) if backward else range(len(xy)-1)
    for k in segments:
        a,b=(k+1,k) if backward else (k,k+1)
        dx,dy=xy[b]-xy[a]
        def yaw_step(h):
            return (dx*math.sin(h)-dy*math.cos(h))/lever
        mid=headings[a]+.5*yaw_step(headings[a])
        headings[b]=headings[a]+yaw_step(mid)
        along=(dx*math.cos(mid)+dy*math.sin(mid))*(-1 if backward else 1)
        if along*gear < -1e-6:
            raise ValueError("기준 곡선이 예약한 바퀴 진행 방향과 불일치")
    return headings


def loaded_exit(planner, a, b, gear):
    """Reverse from the handoff stop into the first unchanged archive vertex.

    Vary axle tangents, not the dock or the aisle. A short first tangent
    swings the front tyres into the wall before the axle clears the bench.
    """
    axle=planner.env.pivots[planner.i]
    basis=np.array([[math.cos(q[2]),math.sin(q[2])] for q in (a,b)])
    origin,end=np.array([a[:2],b[:2]])+axle*basis
    lengths=np.linalg.solve((gear*basis).T,end-origin)
    if min(lengths)<=0: return
    t=np.linspace(0.,1.,max(201,1+math.ceil(np.linalg.norm(end-origin)/.003)))[:,None]
    s=1-t
    for first in (1.,1.1,1.2,1.3):
        for last in (.35,.45,.55):
            p=origin+first*lengths[0]*gear*basis[0]
            q=end-last*lengths[1]*gear*basis[1]
            xy=s**3*origin+3*t*s**2*p+3*t**2*s*q+t**3*end
            tangent=gear*(s**2*(p-origin)+2*t*s*(q-p)+t**2*(end-q))
            angle=np.unwrap(np.arctan2(tangent[:,1],tangent[:,0]))
            delta=np.diff(angle)
            if np.sum(abs(delta))>abs(angle[-1]-angle[0])+.18: continue
            if np.max(abs(delta)/np.linalg.norm(np.diff(xy,axis=0),axis=1))>planner.w/(.22*planner.v): continue
            xy-=axle*np.column_stack((np.cos(angle),np.sin(angle)))
            yield np.column_stack((xy,angle))


def archive_moves(planner, dock):
    i = planner.i
    trips=EXACT["trip_revisions"][i]
    revisions=trips.get(dock,())
    rows=[(rev,accepted_path(planner.m,i,rev)) for rev in revisions]
    if not rows:
        raise ValueError(f"기준 원본에 없는 작업 경로 {dock}")
    if i==0 and dock in ("husky_table1","husky_table2"):
        from wheel_reference import measured_shuttle
        return measured_shuttle(planner,dock,rows[0][0])
    previous = np.array(planner.start)
    moves = []
    def add(poses, gear, ref):
        nonlocal previous
        span = np.abs(np.diff(np.unwrap(poses[:,2]))).sum()
        tracking = planner.env.forward["turn_tracking_m"][i] if span > .1 else planner.env.forward["line_tracking_m"]
        # Every point of the envelope stays within this distance of a sample.
        step = np.linalg.norm(np.diff(poses[:,:2],axis=0),axis=1)
        step += planner.radius*np.abs(np.diff(np.unwrap(poses[:,2])))
        bound = float(step.max()/2)
        cells = crossed_cells(planner.grid, poses)
        motion = Motion(poses, cells, gear, tracking,
                        max(step.sum()/planner.v,span/planner.w), bound, cells)
        feasible=False
        if cells and not any(planner.m.occupied_cells[y,x] for x,y in cells):
            for allowed in (tracking,.032,.024):
                motion.tracking=min(tracking,allowed)
                if planner.safe(motion):
                    feasible=True
                    break
        if not feasible:
            raise ValueError(f"reference {dock} 원본 {ref} 점유·이격 검사 실패 · map {poses[0].round(3)} → {poses[-1].round(3)}")
        # A close wall at one end need not narrow every reservation along the
        # same curve. The scheduler certifies this request per braking block.
        motion.requested_tracking = tracking + .006
        motion.reference = ref
        moves.append(motion)
        previous = poses[-1]
    def turn(angle,ref):
        delta=math.remainder(angle-previous[2],2*math.pi)
        if abs(delta)<.002: return
        count=max(2,math.ceil(abs(delta)*planner.radius/.008)+1)
        poses=np.tile(previous,(count,1));poses[:,2]+=np.linspace(0.,delta,count)
        add(poses,0,ref)
    switch=EXACT.get("revision_transitions",{}).get(dock)
    for rev,path in rows:
        if switch and rev==switch["from"]:
            path=path[:switch["through_vertex"]+1]
        entering=bool(switch and rev==switch["to"])
        if entering:
            # In reference the turn was already underway when CBS replaced the unexecuted
            # suffix. Connect the old turn entrance to the measured new plan origin.
            # The intersection is determined by the two recorded headings in map.
            destination=np.asarray(path[0])
            axes=np.array([[math.cos(q[2]),math.sin(q[2])] for q in (previous,destination)])
            lengths=np.linalg.solve(axes.T,destination[:2]-previous[:2])
            corner=previous[:2]+lengths[0]*axes[0]
            ref=(switch["from"],switch["through_vertex"])
            for j,end in enumerate((corner,destination[:2])):
                if j: turn(destination[2],ref)
                gear=int(np.sign(lengths[j]))
                if gear not in planner.gears:
                    raise ValueError(f"기준 재계획 회전 연결 방향 불일치 {ref}")
                count=max(2,1+math.ceil(abs(lengths[j])/.008))
                xy=np.linspace(previous[:2],end,count)
                add(np.column_stack((xy,np.full(count,previous[2]))),gear,ref)
        for k,(a,b) in enumerate(zip(path,path[1:])):
            ref=(rev,k)
            original=EXACT["plans"][rev-1]["paths"][i]
            connector=i==1 and (a!=original[k] or b!=original[k+1])
            if entering:
                if k<switch["resume_edge"]: continue
                # The new origin was off-grid by 16 mm. Join the first translation
                # from that pose with its actual heading, through the booking of
                # the intermediate cell, without a diagonal steering correction.
                gear=1 if np.subtract(b[:2],a[:2])@np.array([math.cos(a[2]),math.sin(a[2])])>0 else -1
                motion=planner.candidate_motion(previous,b,gear)
                if (motion is None or gear not in planner.gears or
                    min(np.linalg.norm(motion.poses[:,:2]-a[:2],axis=1))>motion.tracking):
                    raise ValueError(f"기준 재계획 첫 셀 연결 실패 {ref}")
                add(motion.poses,gear,ref)
                entering=False
                continue
            distance=math.dist(a[:2],b[:2])
            if distance<1.e-8 and abs(math.remainder(b[2]-a[2],2*math.pi))<1.e-7: continue
            error=math.dist(previous[:2],a[:2])
            if error>.020:
                raise ValueError(f"reference {dock} 원본 {ref} 시작 불연속 {error:.3f} m · {previous[:2]} → {a[:2]}")
            if not moves: previous=np.array([*a[:2],previous[2]])
            if distance<1.e-8:
                turn(b[2]-(math.pi if i else 0.),ref)
                continue
            count=max(81,1+math.ceil(distance/.008))
            if curved(a,b):
                # This is the identical Bézier/axle model shipped in reference.
                poses=np.array([sample(a,b,t,(.16,.13)[i]) for t in np.linspace(0.,1.,count)])
            else:
                xy=np.linspace(a[:2],b[:2],count)
                bearing=math.atan2(b[1]-a[1],b[0]-a[0])
                reverse=math.cos(bearing-a[2])<0
                poses=np.column_stack((xy,np.full(count,bearing+(math.pi if reverse else 0.))))
            delta=poses[1,:2]-poses[0,:2]
            gear=1 if delta@np.array([math.cos(poses[0,2]),math.sin(poses[0,2])])>=0 else -1
            if i:
                if gear>0: poses[:,2]+=math.pi
                gear=-1
            if curved(a,b):
                poses[:,2]=rolling_headings(poses,gear,planner.env.pivots[i])
            if math.dist(poses[0,:2],a[:2])>.003 or math.dist(poses[-1,:2],b[:2])>.003:
                raise ValueError(f"기준 원본 곡선 끝점 불일치 {dock} {ref}")
            changed=i==0 and dock=="husky_final" and a!=original[k]
            if changed:
                for exit_poses in loaded_exit(planner,a,b,gear):
                    try: add(exit_poses,gear,(*ref,"table1_cbs"))
                    except ValueError: continue
                    break
                else: raise ValueError(f"인계 자리에서 적재 출발 궤적 충돌 {ref} · {planner.rejected}")
                continue
            turn(poses[0,2],ref)
            if connector:
                # Use the same low-level adjacent-cell corridor, direction and
                # measured load checks as the rest of the CBS booking.
                motion=planner.candidate_motion(previous,poses[-1],gear)
                if motion is None or not planner.safe(motion):
                    raise ValueError(f"table1 도크 CBS 연결 실패 {ref} · {planner.rejected}")
                motion.reference=(*ref,"table1_cbs")
                motion.requested_tracking=motion.tracking+.006
                moves.append(motion)
                previous=motion.poses[-1]
                continue
            add(poses,gear,ref)
        # Preserve the archived work heading at the work berth.
    turn(rows[-1][1][-1][2]-(math.pi if i else 0.),(rows[-1][0],len(rows[-1][1])-1))
    return moves
