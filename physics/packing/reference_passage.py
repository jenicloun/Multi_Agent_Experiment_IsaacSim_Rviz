"""Connect unchanged portions of a recorded CBS route to the current measured berths."""
import math
from functools import lru_cache
from swept_route import RouteSearch


def reference_moves(planner,dock=None):
    m,i=planner.m,planner.i
    source=getattr(m,"reference_paths",{}).get(i,())
    if not source: return None
    start,goal=planner.start,planner.goal
    direct=math.dist(start[:2],goal[:2])
    if direct<planner.grid.resolution: return None
    # Rank complete trips by their original endpoints before checking their
    # subpaths. The historical Piper heading was relative to the working front.
    def ends(row):
        points=row["map_poses"]
        return math.dist(start[:2],points[0][:2])+math.dist(goal[:2],points[-1][:2])
    name=("husky_panda","jackal_piper")[i]
    revision=getattr(m,"reference_legs",{}).get(name,{}).get(dock)
    if revision is not None:
        source=[row for row in source if row["revision"]==revision]
    moves={}
    choices={}
    ordered=[]
    for row in sorted(source,key=ends)[:4]:
        work_offset=math.pi if i and planner.gears==(-1,) else 0.
        points=[(x,y,math.remainder(yaw-work_offset,2*math.pi)) for x,y,yaw in row["map_poses"]]
        runs=[]
        span=[]
        for index,(a,b) in enumerate(zip(points,points[1:])):
            key=(a,b)
            if key not in moves:
                gears=(0,) if math.dist(a[:2],b[:2])<1.e-6 else planner.gears
                moves[key]=None
                for gear in gears:
                    candidate=planner.candidate_motion(a,b,gear)
                    if candidate is not None and planner.safe(candidate):
                        candidate.reference=(row["revision"],index)
                        moves[key]=candidate
                        break
            if moves[key] is None:
                if span: runs.append(span)
                span=[]
                continue
            span.append(key)
            for offset in range(len(span)):
                path=tuple(span[offset:])
                first,last=path[0][0],path[-1][1]
                length=sum(math.dist(a[:2],b[:2]) for a,b in path)
                access=math.dist(start[:2],first[:2])+math.dist(last[:2],goal[:2])
                if length<planner.grid.resolution or access>direct+planner.grid.resolution: continue
                turn=sum(abs(math.remainder(b[2]-a[2],2*math.pi)) for a,b in path)
                choices[path]=(-length,access+turn*planner.v/planner.w)
        if span: runs.append(span)
        if revision is not None:
            # Keep the ordered portions between the projections of the current
            # berths. Only a physically rejected gap needs a fresh connector.
            start_idx=min(range(len(points)),key=lambda k:math.dist(start[:2],points[k][:2]))
            goal_idx=max(range(start_idx,len(points)),key=lambda k:(-math.dist(goal[:2],points[k][:2]),k))
            for run in runs:
                kept=[edge for edge in run if start_idx<=moves[edge].reference[1]<goal_idx]
                if kept and sum(math.dist(a[:2],b[:2]) for a,b in kept)>=planner.grid.resolution:
                    ordered.append(kept)
    @lru_cache(maxsize=24)
    def connect(a,b):
        if math.dist(a[:2],b[:2])<1.e-7 and abs(math.remainder(a[2]-b[2],2*math.pi))<1.e-6: return []
        search=RouteSearch(m,i,a,b,planner.peer_cost)
        gears=(0,) if math.dist(a[:2],b[:2])<1.e-7 else planner.gears
        for gear in gears:
            move=search.candidate_motion(a,b,gear)
            if move is not None and search.safe(move): return [move]
        if i==0 and math.dist(a[:2],b[:2])>planner.grid.resolution:
            # A shifted berth can end alongside an old pivot. Test driving
            # to its surveyed location and turning there, in either order.
            # This avoids first overshooting it and then reversing to it.
            for mid,pivot_first in (((*a[:2],b[2]),True),((*b[:2],a[2]),False)):
                if abs(math.remainder(a[2]-b[2],2*math.pi))<.02: break
                for gear in planner.gears:
                    first=search.candidate_motion(a,mid,0 if pivot_first else gear)
                    if first is None or not search.safe(first): continue
                    last=search.candidate_motion(mid,b,gear if pivot_first else 0)
                    if last is not None and search.safe(last): return [first,last]
        return search.solve(limit=3000)
    def translational_length(run):
        return sum(math.dist(a[:2],b[:2]) for a,b in run)
    def aligned(p,q,heading):
        direction=math.atan2(q[1]-p[1],q[0]-p[0])
        return abs(math.sin(direction-heading))<.26 and abs(math.remainder(p[2]-q[2],2*math.pi))<.27
    if ordered:
        first,last=ordered[0],ordered[-1]
        # An old docking turn serves its old approach. Retain the adjacent
        # straight when the new berth already faces along that straight.
        while len(first)>1 and moves[first[0]].gear==0 and aligned(start,first[0][1],first[0][1][2]):
            first.pop(0)
        while len(last)>1 and moves[last[-1]].gear==0 and aligned(last[-1][0],goal,last[-1][0][2]):
            last.pop()
        route=[]
        # Anchor on the longest surviving passage. A short earlier island
        # must never displace the original through aisle when its exit is blocked.
        anchor=max(range(len(ordered)),key=lambda n:translational_length(ordered[n]))
        main=ordered[anchor]
        route=[moves[e] for e in main]
        left,right=main[0][0],main[-1][1]
        for run in reversed(ordered[:anchor]):
            join=connect(run[-1][1],left)
            if join is not None and connect(start,run[0][0]) is not None:
                route=[moves[e] for e in run]+join+route
                left=run[0][0]
        for run in ordered[anchor+1:]:
            join=connect(right,run[0][0])
            if join is not None and connect(run[-1][1],goal) is not None:
                route.extend(join+[moves[e] for e in run])
                right=run[-1][1]
        prefix=connect(start,left)
        if prefix is not None:
            end=connect(right,goal)
            if end is not None: return prefix+route+end
    for path in sorted(choices,key=choices.get)[:8]:
        # The short dock connector can reject an end pose cheaply. Cache the
        # result when two historical revisions share the same long straight.
        suffix=connect(path[-1][1],goal)
        if suffix is None: continue
        prefix=connect(start,path[0][0])
        if prefix is not None:
            return prefix+[moves[key] for key in path]+suffix
    return None
