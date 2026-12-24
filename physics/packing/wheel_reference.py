"""Use reference's wheel-driven shuttle geometry as the spatial reference for fresh reservations."""
import json
import math
from functools import lru_cache
from itertools import groupby

import numpy as np

from assets import ASSETS, EXACT, HERE, PIN
from swept_route import Motion, crossed_cells


@lru_cache(maxsize=1)
def source():
    location=ASSETS if PIN.is_dir() else HERE
    saved=json.loads((location/"wheel_routes.json").read_text())
    if (saved["source_run"],saved["source_sha256"],saved["frame"]) != (
            EXACT["source_run"],EXACT["source_sha256"],"map"):
        raise ValueError("reference CBS와 측정 경로의 실행 ID·소스·좌표계 불일치")
    return saved["legs"]


def matched_vertices(centers, prediction, radius):
    """Match successive original CBS events to ordered wheel poses, including rotations."""
    distances=np.linalg.norm(centers[None,:,:2]-prediction[:,None,:2],axis=2)
    heading=centers[None,:,2]-prediction[:,None,2]
    distances+=radius*np.abs(np.arctan2(np.sin(heading),np.cos(heading)))
    cost=np.full(len(centers),np.inf)
    cost[0]=0.
    parents=[]
    for row in distances[1:]:
        best=np.minimum.accumulate(cost)
        parents.append(np.maximum.accumulate(np.where(cost<=best,np.arange(len(cost)),0)))
        cost=row+best
    indices=[len(centers)-1]
    for prev in reversed(parents):
        indices.append(int(prev[indices[-1]]))
    return list(reversed(indices))


def measured_shuttle(planner, dock, revision):
    raw=np.array(source()[dock]["poses"],dtype=float)
    predicted=np.asarray(EXACT["plans"][revision-1]["paths"][0])
    if math.dist(planner.start[:2],predicted[0,:2])>planner.grid.resolution:
        raise ValueError(f"reference {dock} 원본 시작 및 현 위치 불연속 {planner.start}")
    raw[:,2]=np.unwrap(raw[:,2])
    milestones=matched_vertices(raw,predicted,planner.radius)
    # Blend the small measured berth residuals into the first and last two
    # wheel samples. The destination remains the current mission's exact dock.
    for index,neighbor,target in ((0,1,planner.start),(-1,-2,planner.goal)):
        offset=np.asarray(target)-raw[index]
        offset[2]=math.remainder(offset[2],2*math.pi)
        raw[index]+=offset
        raw[neighbor]+=.5*offset
    delta=np.diff(raw,axis=0)
    heading=(raw[1:,2]+raw[:-1,2])/2
    along=delta[:,0]*np.cos(heading)+delta[:,1]*np.sin(heading)
    # A skid pivot moves base_link about the rolling axle even at zero
    # longitudinal speed. Keep that motion in the swept reservation.
    pivots=(abs(delta[:,2])>.055)&(abs(along)<np.maximum(.014,.13*abs(delta[:,2])))
    gears=np.where(pivots,0,np.where(along>=0,1,-1))
    edge=np.searchsorted(milestones[1:],np.arange(len(delta)),side="right")
    moves=[]
    for (gear,k), group in groupby(range(len(delta)),lambda j:(int(gears[j]),int(edge[j]))):
        indices=list(group)
        samples=[raw[indices[0]]]
        for j in indices:
            length=np.linalg.norm(delta[j,:2])+planner.radius*abs(delta[j,2])
            count=max(1,math.ceil(length/.008))
            samples.extend(raw[j]+t*delta[j] for t in np.arange(1,count+1)/count)
        poses=np.asarray(samples)
        cells=crossed_cells(planner.grid,poses)
        if not cells or any(planner.m.occupied_cells[y,x] for x,y in cells):
            raise ValueError(f"reference {dock} 실측 구간 {k} 점유지도 간섭")
        steps=np.diff(poses,axis=0)
        ds=np.linalg.norm(steps[:,:2],axis=1)
        dh=np.abs(steps[:,2])
        track=planner.env.forward["turn_tracking_m"][0] if dh.sum()>.08 else planner.env.forward["line_tracking_m"]
        bound=float((ds+planner.radius*dh).max()/2)
        move=Motion(poses,cells,gear,track,float(np.maximum(ds/planner.v,dh/planner.w).sum()),bound,cells)
        for limit in (track,.032,.024):
            move.tracking=min(track,limit)
            if planner.safe(move): break
        else:
            raise ValueError(f"reference {dock} 실측 구간 {k} 현재 적재 외곽 또는 작업 공간 간섭 {poses[0]} → {poses[-1]}")
        move.requested_tracking=track+.006
        move.reference=(revision,k,"measured")
        moves.append(move)
    return moves
