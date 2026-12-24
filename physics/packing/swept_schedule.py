"""Time reservations for the two measured full-body sweeps in the shared map."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import ConvexHull

from footprint import PEER_PADDING_M
from swept_route import Motion,RouteSearch
from path_conflicts import joint_schedule


@dataclass
class Block:
    poses: np.ndarray
    gear: int
    tracking: float
    margin: float
    arrival: str = ""
    cells: tuple = ()
    reference: tuple = ()
    speed_limit: float = math.inf
    vertex_stop: bool = False


def face_samples(grid, poses):
    """Insert a measured-frame waypoint inside every intermediate crossed cell."""
    coords=grid.local(poses[:,:2])/grid.resolution
    cells=np.floor(coords).astype(int)
    result=[poses[0]]
    for j,(a,b) in enumerate(zip(coords,coords[1:])):
        events=[]
        for axis,step in enumerate(cells[j+1]-cells[j]):
            sign=int(np.sign(step))
            if sign:
                for k in range(cells[j,axis],cells[j+1,axis],sign):
                    events.append((k+int(sign>0)-a[axis])/(b[axis]-a[axis]))
        events.sort()
        delta=poses[j+1]-poses[j]
        delta[2]=math.remainder(delta[2],2*math.pi)
        for u,v in zip(events,events[1:]):
            if v-u<1e-9:
                raise ValueError("격자 꼭짓점 통과로 4방향 연결 불가")
            result.append(poses[j]+delta*((u+v)/2))
        result.append(poses[j+1])
    return np.asarray(result)


def certify_tracking(planner,block,requested):
    """Use the local swept clearance, at millimetre precision, for this booking."""
    lower=math.floor(block.tracking*1000)
    upper=round(requested*1000)
    segment=Motion(block.poses,block.cells,block.gear,requested,0.,block.margin)
    if planner.safe(segment): return requested
    upper-=1
    while lower<upper:
        # Only a constrained block needs further clearance queries. The
        # lower bound has passed the static check over the complete edge.
        trial=(lower+upper+1)//2
        segment.tracking=trial/1000.
        if planner.safe(segment):
            lower=trial
        else:
            upper=trial-1
    return max(block.tracking,lower/1000.)


def partition(planner,move):
    blocks=[]
    p=face_samples(planner.grid,move.poses)
    if len(p)<2: return []
    # Each reservation lasts one nominal tick. Partition using the
    # larger of translation and rotation times, including near stops.
    delta=np.diff(p,axis=0)
    delta[:,2]=(delta[:,2]+math.pi)%(2*math.pi)-math.pi
    times=np.maximum(np.linalg.norm(delta[:,:2],axis=1)/planner.v,np.abs(delta[:,2])/planner.w)
    first=0
    elapsed=0.
    cells=planner.grid.indices(p[:,:2])
    transitions=0
    for j,seconds in enumerate(times,1):
        crosses=int(np.any(cells[j]!=cells[j-1]))
        if (elapsed+seconds>.35 or transitions+crosses>1) and j>first+1:
            blocks.append(Block(p[first:j],move.gear,move.tracking,move.bound))
            first=j-1
            elapsed=0.
            transitions=0
        transitions+=crosses
        elapsed+=seconds
    blocks.append(Block(p[first:],move.gear,move.tracking,move.bound))
    # Allocate every grid action to the matching continuous sweep by progress.
    # The scheduler retains both the nominal cells and the physical geometry.
    displacements=np.array([np.linalg.norm(np.diff(b.poses[:,:2],axis=0),axis=1).sum() for b in blocks])
    progress=np.cumsum(displacements)
    ends=(np.rint(progress/progress[-1]*(len(move.passage)-1)).astype(int)
          if progress[-1]>1e-10 else np.zeros(len(blocks),int))
    ends[-1]=len(move.passage)-1
    start=0
    for b,end in zip(blocks,ends):
        b.reference=getattr(move,"reference",())
        if "vertex" in b.reference:
            # Book each cell at its actual face crossing. Proportional
            # distance rounding can release the next cell before reaching
            # its face and disconnect the first block of a renewed lease.
            from swept_route import crossed_cells
            b.cells=tuple(crossed_cells(planner.grid,b.poses))
            if not b.cells:raise ValueError("예측선의 대각 격자 통과")
        else:
            b.cells=tuple(move.passage[start:end+1])
        if hasattr(move,"requested_tracking"):
            b.tracking=certify_tracking(planner,b,move.requested_tracking)
        start=end
    if blocks and "vertex" in blocks[-1].reference:blocks[-1].vertex_stop=True
    return blocks


def prepared_blocks(planner,dock):
    """A previous spatial solution is an option only under today's measured geometry."""
    m,i=planner.m,planner.i
    name=("husky_panda","jackal_piper")[i]
    entry=getattr(m,"prepared_connections",{}).get(name,{}).get(dock)
    if not entry: return None
    options=entry if isinstance(entry,list) else [entry]
    revision=getattr(m,"reference_legs",{}).get(name,{}).get(dock)
    for option in sorted(options,key=lambda opt: math.dist(opt["start"][:2],planner.start[:2])):
        if revision is not None and option.get("reference_revision")!=revision: continue
        result=validate_prepared(planner,dock,option)
        if result: return result
    return None


def validate_prepared(planner,dock,entry):
    from swept_route import Motion,crossed_cells
    from cardinal_passage import merge
    m=planner.m
    x,y,h=entry["goal"]
    if math.dist((x,y),planner.goal[:2])>.00001 or abs(math.remainder(math.radians(h)-planner.goal[2],2*math.pi))>.00001:
        return None
    route=[]
    rejoin=False
    for row in entry["blocks"]:
        b=Block(np.asarray(row["poses"]),row["gear"],row["tracking"],row["margin"],row["arrival"],tuple(map(tuple,row["cells"])),tuple(row.get("reference",())))
        if not route:
            from swept_execution import body_error
            if body_error(b,planner.start,planner.hull)[0]>b.tracking:
                if math.dist(planner.start[:2],b.poses[0,:2])>2*planner.grid.resolution: return None
                rejoin=True
        elif np.linalg.norm(route[-1].poses[-1,:2]-b.poses[0,:2])>1.e-5 or abs(math.remainder(route[-1].poses[-1,2]-b.poses[0,2],2*math.pi))>1.e-5:
            return None
        occupied=m.occupied_cells
        physical=crossed_cells(planner.grid,b.poses)
        if not physical or b.gear not in (0,*planner.gears) or any(
                not (0<=cx<planner.grid.width and 0<=cy<planner.grid.height) or occupied[cy,cx] for cx,cy in [*physical,*b.cells]): return None
        if not planner.safe(Motion(b.poses,physical,b.gear,b.tracking,0.,b.margin)): return None
        route.append(b)
    if rejoin:
        joined=reconnect(m,planner.i,planner.start,route)
        if joined is None: return None
        route,_=joined
    if not route or route[-1].arrival!=dock or not merge([b.cells for b in route]): return None
    return route


def build_blocks(m,robot,start,docks,peer_cost=None):
    blocks=[]
    solved={}
    for name in docks:
        x,y,h=m.jobs[("husky_panda","jackal_piper")[robot]]["work_poses_map"][name]
        goal=(x,y,math.radians(h))
        planner=RouteSearch(m,robot,start,goal,peer_cost)
        from assets import EXACT
        if EXACT and name in EXACT["trip_revisions"][robot]:
            from archive_drive import archive_moves
            from vertex_route import enabled,VertexSearch
            moves=VertexSearch(planner,name).solve() if enabled() else archive_moves(planner,name)
            for move in moves:
                blocks.extend(partition(planner,move))
            blocks[-1].arrival=name
            start=goal
            continue
        prepared=prepared_blocks(planner,name) if peer_cost is None and not EXACT else None
        if prepared:
            blocks.extend(prepared)
            start=goal
            continue
        key=(tuple(start),goal)
        if key not in solved:
            from reference_passage import reference_moves
            moves=reference_moves(planner,name) if peer_cost is None and not EXACT else None
            solved[key]=moves if moves is not None else planner.solve()
        moves=solved[key]
        if moves is None:
            raise ValueError(f"{name} 곡선 경로 실패 · 시작 {start} · 탐색 {planner.checked}개 · {planner.rejected}")
        for move in moves:
            blocks.extend(partition(planner,move))
        blocks[-1].arrival=name
        start=goal
    return blocks


def shape(hull,block):
    p=block.poses
    c,s=np.cos(p[:,2]),np.sin(p[:,2])
    rotations=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
    xy=(hull@rotations+p[:,None,:2]).reshape(-1,2)
    convex=ConvexHull(xy)
    pad=block.tracking+block.margin+PEER_PADDING_M
    return xy[convex.vertices],convex.equations[:,:2],pad,xy.min(axis=0)-pad,xy.max(axis=0)+pad


def broad_matrix(m,blocks):
    # Disjoint map-aligned bounds prove the complete padded bodies disjoint.
    # Ambiguous pairs can still be resolved by the height-resolved solids.
    bounds=[]
    for i,route in enumerate(blocks):
        hull=m.envelopes.padded_hull(i,m.envelopes.cargo[i],0.)[0]
        moving=[]
        parked=[]
        for b in route:
            p=b.poses
            c,s=np.cos(p[:,2]),np.sin(p[:,2])
            xy=hull@np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)+p[:,None,:2]
            pad=b.tracking+PEER_PADDING_M
            if not parked: parked.append((xy[0].min(axis=0)-pad,xy[0].max(axis=0)+pad))
            parked.append((xy[-1].min(axis=0)-pad,xy[-1].max(axis=0)+pad))
            moving.append((xy.min(axis=(0,1))-pad-b.margin,xy.max(axis=(0,1))+pad+b.margin))
        bounds.append([np.asarray(parked),np.asarray(moving)])
    lookup={}
    for a in (0,1):
        for b in (0,1):
            left,right=bounds[0][a],bounds[1][b]
            lookup[a,b]=np.all((left[:,None,0]<=right[:,1])&(right[:,0]<=left[:,None,1]),axis=2)
    reserve_cells(blocks,lookup)
    return lookup


def clash_matrix(m,blocks):
    def shapes(i):
        hull=m.envelopes.padded_hull(i,m.envelopes.cargo[i],0.)[0]
        # A waiting agent owns the actual end pose, including its tracking margin.
        moving=[shape(hull,b) for b in blocks[i]]
        points=[blocks[i][0].poses[:1]]+[b.poses[-1:] for b in blocks[i]]
        margin=[blocks[i][0].tracking]+[b.tracking for b in blocks[i]]
        waiting=[shape(hull,Block(p,0,t,0.)) for p,t in zip(points,margin)]
        return moving,waiting
    left,right=shapes(0),shapes(1)
    lookup={}
    from swept_parts import intervals,clash as parts_clash
    parts=getattr(m,"navigation_parts",{})
    # The full XY hull remains the broad phase. Resolve only its false
    # positives using the measured, height-resolved USD collision solids.
    cache={}
    def section(i,adv,j):
        key=(i,adv,j)
        if key not in cache:
            route=blocks[i]
            b=route[j] if adv else route[max(0,j-1)]
            points=b.poses if adv else (b.poses[-1:] if j else b.poses[:1])
            cache[key]=intervals(parts[i],points,b.tracking,b.margin if adv else 0.)
        return cache[key]
    for adv0,ls in zip((1,0),left):
        for adv1,rs in zip((1,0),right):
            lo=np.array([s[3] for s in rs]); hi=np.array([s[4] for s in rs])
            table=np.zeros((len(ls),len(rs)),dtype=bool)
            for i,(a,ax,pa,amin,amax) in enumerate(ls):
                for j in np.flatnonzero(np.all((hi>=amin)&(lo<=amax),axis=1)):
                    b,bx,pb,_,_=rs[j]
                    axes=np.vstack((ax,bx,np.eye(2))).T
                    ap,bp=a@axes,b@axes
                    gap=(pa+pb)*np.abs(axes).sum(axis=0)
                    table[i,j]=not np.any((ap.max(axis=0)+gap<bp.min(axis=0))|(bp.max(axis=0)+gap<ap.min(axis=0)))
            if len(parts)==2:
                for i,j in zip(*np.nonzero(table)):
                    table[i,j]=parts_clash(section(0,adv0,i),section(1,adv1,j))
            lookup[adv0,adv1]=table
    reserve_cells(blocks,lookup)
    return lookup


def reserve_cells(blocks,lookup):
    # CBS checks the accepted discrete route as well as its continuous envelope.
    if all(all(b.cells for b in route) for route in blocks):
        for advances,table in lookup.items():
            owners=[]
            for i,adv in enumerate(advances):
                route=blocks[i]
                spans=[b.cells for b in route] if adv else [(route[0].cells[0],)]+[(b.cells[-1],) for b in route]
                at={}
                for k,cells in enumerate(spans):
                    for cell in cells: at.setdefault(tuple(cell),[]).append(k)
                owners.append(at)
            for cell in owners[0].keys() & owners[1].keys():
                table[np.ix_(owners[0][cell],owners[1][cell])]=True


def reserve(m,blocks,matrix=None):
    if matrix is None:
        try:
            return reserve(m,blocks,broad_matrix(m,blocks))
        except ValueError:
            matrix=clash_matrix(m,blocks)
    paths,nodes=joint_schedule(m,blocks,matrix)
    entries=[[p.index(k) for k in range(1,len(bs)+1)] for p,bs in zip(paths,blocks)]
    gates=[[],[]]
    for i,bs in enumerate(blocks):
        # Release shared space by measured completion, independently of wall-clock slip.
        for k in range(len(bs)):
            enter=entries[i][k]
            occupied=matrix[1,1][k,:] if i==0 else matrix[1,1][:,k]
            prior=[j+1 for j in np.flatnonzero(occupied) if entries[1-i][j]<enter]
            stationary=matrix[1,0][k,:] if i==0 else matrix[0,1][:,k]
            for j in np.flatnonzero(stationary):
                if j<len(blocks[1-i]) and entries[1-i][j]<enter: prior.append(j+1)
            gates[i].append(int(max(prior,default=0)))
    # Move idle slots to the first real conflict, respecting the same
    # precedence and matrix. Nominal time then describes independent dispatch.
    counts=[0,0]
    compact=[[0],[0]]
    while counts!=list(map(len,blocks)):
        for inc in ((1,1),(1,0),(0,1)):
            if any(d and (k==len(blocks[i]) or counts[1-i]<gates[i][k])
                   for i,(d,k) in enumerate(zip(inc,counts))):
                continue
            if matrix[inc][tuple(counts)]: continue
            counts=[k+d for k,d in zip(counts,inc)]
            for seq,k in zip(compact,counts): seq.append(k)
            break
        else:
            return paths,gates,nodes
    return compact,gates,nodes

def handoff_reservation(m,blocks,requested):
    """If both final poses conflict, release a measured safe prefix to the later arrival."""
    from swept_timing import travel_seconds
    endpoints=[]
    for route in blocks:
        b=route[-1]
        endpoints.append([Block(b.poses[-1:],0,b.tracking,0.,cells=b.cells[-1:])])
    if not clash_matrix(m,endpoints)[0,0][-1,-1]: return None
    moving=[i for i in range(2) if requested[i]]
    order=sorted(moving,key=lambda i:sum(travel_seconds(m,i,b) for b in blocks[i]),reverse=True)
    egress={}
    for test in (broad_matrix,clash_matrix):
        matrix=test(m,blocks)
        if test is broad_matrix:
            # Near a held berth, resolve the stationary peer's exact height
            # sections so a bounding-box corner cannot shorten the approach.
            for i in order:
                thin=list(blocks)
                thin[1-i]=thin[1-i][-1:]
                strip=clash_matrix(m,thin)
                for a in (0,1):
                    if i==0: matrix[a,0][:,-1]=strip[a,0][:,-1]
                    else: matrix[0,a][-1,:]=strip[0,a][-1,:]
        for i in order:
            peer=1-i
            if i not in egress:
                from carton_egress import viable_frontier
                egress[i]=viable_frontier(m,i,blocks,requested)
            viable,evidence=egress[i] or (None,None)
            # Forward-only progress is retained in the shortened CBS problem. A
            # temporary stop is never a work-dock visit. Its endpoint stays reserved.
            for length in range(len(blocks[i])-1,-1 if viable is not None else 0,-1):
                n=[len(route) for route in blocks]
                n[i]=length
                if matrix[0,0][tuple(n)]: continue
                if viable is not None and not viable(length): continue
                routes=blocks.copy()
                routes[i]=routes[i][:length]
                reduced={advance:table[:n[0]+1-advance[0],:n[1]+1-advance[1]]
                         for advance,table in matrix.items()}
                if not length:
                    first=blocks[i][0]
                    routes[i]=[Block(first.poses[:1],0,first.tracking,0.,cells=first.cells[:1])]
                try: booking=reserve(m,routes,reduced if length else None)
                except ValueError: continue
                return routes,booking,dict(robot=i,peer=peer,remaining_dock=requested[i][-1],
                    terminal_poses=[route[-1].poses[-1].tolist() for route in blocks],
                    safe_stop=routes[i][-1].poses[-1].tolist(),remaining_blocks=len(blocks[i])-length,
                    loaded_exit_forecast=evidence)
    raise ValueError("인계 도크 정지 점유 충돌 · 양쪽의 안전한 중간 정차 예약을 찾지 못함")


def parallel_passages(m,i,route):
    """Enumerate adjacent parallel passages by extending two opposed straight approaches."""
    from swept_route import Motion, crossed_cells
    from cardinal_passage import merge
    from itertools import groupby
    grid=m.navigation_grid
    planner=RouteSearch(m,i,route[0].poses[0],route[-1].poses[-1])
    def heading(b):
        if not b.gear: return None
        angle=b.poses[:,2]-grid.origin[2]
        h=round(angle[0]/(math.pi/2))
        if np.max(abs((angle-h*math.pi/2+math.pi)%(2*math.pi)-math.pi))>.001: return None
        return (h+2*int(b.gear<0))%4
    spans=[(h,list(group)) for h,group in groupby(range(len(route)),lambda j:heading(route[j])) if h is not None]
    for k,(h,straight) in enumerate(spans[1:-1],1):
        before,entry=spans[k-1]
        after,leave=spans[k+1]
        if after!=(before+2)%4 or (h-before)%2!=1: continue
        lo,hi=entry[len(entry)//2],leave[len(leave)//2]
        if any(b.arrival for b in route[lo:hi+1]): continue
        a,z=route[lo],route[hi]
        from planner import DIR
        for count in range(1,max(grid.width,grid.height)):
            di=np.array(DIR[before])*count
            delta=grid.centers(di)-grid.centers((0,0))
            shift=np.r_[delta,0.]
            first=planner.candidate_motion(a.poses[0],a.poses[-1]+shift,a.gear,a.cells[0],tuple(map(int,a.cells[-1]+di)))
            last=planner.candidate_motion(z.poses[0]+shift,z.poses[-1],z.gear,tuple(map(int,z.cells[0]+di)),z.cells[-1])
            if first is None or last is None or not planner.safe(first) or not planner.safe(last): break
            moved=[]
            for block in route[lo+1:hi]:
                poses=block.poses+shift
                cells=[tuple(map(int,c+di)) for c in block.cells]
                swept=crossed_cells(grid,poses)
                if not swept or any(not (0<=x<grid.width and 0<=y<grid.height)
                                    or m.occupied_cells[y,x] for x,y in cells+swept): break
                if not planner.safe(Motion(poses,swept,block.gear,block.tracking,0.,block.margin)): break
                moved.append(Block(poses,block.gear,block.tracking,block.margin,cells=tuple(cells)))
            else:
                candidate=route[:lo]+partition(planner,first)+moved+partition(planner,last)+route[hi+1:]
                merge([b.cells for b in candidate])
                yield candidate
                continue
            break


def passing_routes(m,blocks,poses,sequence):
    """Test the fixed sweeps and search spatial alternatives for either participant."""
    from scipy.ndimage import distance_transform_edt
    from swept_timing import travel_seconds
    def score(routes):
        # A timetable with both participants advancing has no reservation idle.
        # Price the expensive height-resolved matrix only if broad bounds need it.
        lookup=broad_matrix(m,routes)
        try:
            timetable,_=joint_schedule(m,routes,lookup)
        except ValueError:
            timetable=None
        if timetable is None or any(any(a==b<len(route) for a,b in zip(row,row[1:]))
                                    for row,route in zip(timetable,routes)):
            lookup=clash_matrix(m,routes)
            try: timetable,_=joint_schedule(m,routes,lookup)
            except ValueError: return (math.inf,)*3
        lengths=[[travel_seconds(m,i,b) for b in route] for i,route in enumerate(routes)]
        idle=[0.,0.]
        longest=total=elapsed=0.
        for a,b in zip(zip(*timetable),zip(*[p[1:] for p in timetable])):
            dt=max((lengths[i][u] for i,(u,v) in enumerate(zip(a,b)) if u<v),default=0.)
            for i,(u,v) in enumerate(zip(a,b)):
                if u==v and u<len(routes[i]):
                    idle[i]+=dt
                    total+=dt
                else: idle[i]=0.
            longest=max(longest,*idle)
            elapsed+=dt
        return longest,total,elapsed
    best=blocks
    value=score(best)
    if value[0]<=5.: return best
    for i in (1,0):
        for route in parallel_passages(m,i,blocks[i]):
            trial=blocks.copy()
            trial[i]=route
            candidate=score(trial)
            if candidate<value: best,value=trial,candidate
            if value[0]<=5.: return best
    if math.isfinite(value[0]): return best
    grid=m.navigation_grid
    y,x=np.indices(m.occupied_cells.shape)
    centers=grid.centers(np.stack((x,y),axis=-1))
    for i in (1,0):
        peer=1-i
        occupied=np.zeros_like(m.occupied_cells,dtype=bool)
        hull=m.envelopes.padded_hull(peer,m.envelopes.cargo[peer],0.)[0]
        for b in blocks[peer]:
            _,_,_,low,high=shape(hull,b)
            occupied|=np.all((centers>=low)&(centers<=high),axis=2)
        distance=distance_transform_edt(~occupied)*grid.resolution
        body=m.envelopes.padded_hull(i,m.envelopes.cargo[i],0.)[0]
        radius=np.linalg.norm(body,axis=1).max()+PEER_PADDING_M
        cost=6.*np.maximum(0.,1.-distance/(radius+grid.resolution))
        trial=blocks.copy()
        try: trial[i]=build_blocks(m,i,poses[i],sequence[i],cost)
        except ValueError: continue
        candidate=score(trial)
        if candidate<value: best,value=trial,candidate
        if value[0]<=5.: break
    if not math.isfinite(value[0]):
        raise ValueError("현재 두 작업 도크의 공간 후보에서 교행 예약 실패")
    return best

def reconnect(m,robot,pose,remaining,*,fixed_gear=False):
    """Reconnect from feedback to a nearby remaining booking before its next dock."""
    if not remaining: return None
    search=RouteSearch(m,robot,pose,remaining[0].poses[-1])
    travelled=0.
    for j,b in enumerate(remaining):
        travelled+=sum(np.linalg.norm(np.diff(b.poses[:,:2],axis=0),axis=1))
        # Search only the local corridor that is already in the current plan.
        if travelled>max(1.,4.*search.v/search.w): break
        gears=(b.gear,) if fixed_gear or not b.gear else search.gears
        for gear in gears:
            if not gear and math.dist(pose[:2],b.poses[-1,:2])>.012: continue
            candidate=search.candidate_motion(pose,b.poses[-1],gear,goal=b.cells[-1] if b.cells else None)
            if candidate is None or not search.safe(candidate): continue
            route=partition(search,candidate)
            if not route: continue
            # A rejoin must not jump across a different aisle or take a
            # looping detour outside the currently booked local passage.
            centers=m.navigation_grid.centers(candidate.cells)
            original=np.vstack([part.poses[:,:2] for part in remaining[:j+1]])
            if np.linalg.norm(centers[:,None,:]-original[None,:,:],axis=2).min(axis=1).max()>(
                    b.tracking+search.grid.resolution): continue
            if b.cells and route[-1].cells[-1]!=b.cells[-1]: continue
            route[-1].arrival=b.arrival
            return route+remaining[j+1:],j
        if b.arrival: break
    return None


def stopped_rejoin(m,robot,pose,remaining):
    """Return to this original booked edge from a stopped measured skid pose."""
    if not remaining: return None
    gear=remaining[0].gear
    if not gear: return None
    search=RouteSearch(m,robot,pose,remaining[-1].poses[-1])
    options=[]
    for j,b in enumerate(remaining):
        end=b.poses[-1]
        dx,dy=end[:2]-np.asarray(pose[:2])
        length=math.hypot(dx,dy)
        if length<.006: continue
        bearing=math.atan2(dy,dx)+(math.pi if gear<0 else 0.)
        first=abs(math.remainder(bearing-pose[2],2*math.pi))
        last=abs(math.remainder(end[2]-bearing,2*math.pi))
        if first+last<=math.pi/2:
            options.append(((first+last)/search.w+length/search.v,j,bearing))
    for _,j,bearing in sorted(options):
        end=remaining[j].poses[-1]
        aligned=(*pose[:2],bearing)
        straight=(*end[:2],bearing)
        commands=[(pose,aligned,0),(aligned,straight,gear),(straight,end,0)]
        old=np.vstack([b.poses[:,:2] for b in remaining[:j+1]])
        tube=max(b.tracking for b in remaining[:j+1])
        route=[]
        for a,z,g in commands:
            if g==0 and abs(math.remainder(z[2]-a[2],2*math.pi))<1e-6: continue
            motion=search.candidate_motion(a,z,g)
            if motion is None or not search.safe(motion): break
            # Check every new pose inside the original local passage, and
            # check that even the intermediate part of the old passage is
            # covered. This cannot jump across an original corner.
            if g:
                gap=np.linalg.norm(motion.poses[:,None,:2]-old[None,:,:],axis=2)
                if max(gap.min(axis=0).max(),gap.min(axis=1).max())>tube+search.grid.resolution/2: break
            motion.reference=remaining[0].reference
            motion.requested_tracking=motion.tracking+.006
            route.extend(partition(search,motion))
        else:
            if route and route[-1].cells[-1]==remaining[j].cells[-1]:
                route[-1].arrival=remaining[j].arrival
                return route+remaining[j+1:],j
    return None


def stopped_corner(m,robot,pose,remaining):
    """Rebook a missed stationary turn at a measured pose in its original tube."""
    if not remaining: return None
    pivot=next((k for k,b in enumerate(remaining) if not b.gear),None)
    if pivot is None: return None
    out=next((k for k in range(pivot+1,len(remaining)) if remaining[k].gear),None)
    if out is None or any(b.arrival for b in remaining[:out]): return None
    corner=remaining[pivot].poses[0,:2]
    # Only the tail at the same corner, followed by turns about that point.
    if any(np.linalg.norm(b.poses[:,:2]-corner,axis=1).max()>b.tracking
           for b in remaining[:pivot]): return None
    if any(np.linalg.norm(b.poses[:,:2]-corner,axis=1).max()>.001
           for b in remaining[pivot:out]): return None
    pivot_tube=min(b.tracking for b in remaining[:out])
    if math.dist(pose[:2],corner)>pivot_tube: return None
    first=remaining[out]
    heading=first.poses[0,2]
    original_turn=sum(np.diff(np.unwrap(b.poses[:,2])).sum() for b in remaining[pivot:out])
    turn=math.remainder(heading-pose[2],2*math.pi)
    if turn*original_turn<0 and abs(turn)>m.cfg["yaw_tolerance_rad"]: return None
    search=RouteSearch(m,robot,pose,first.poses[-1])
    aligned=(*pose[:2],heading)
    head=[]
    if abs(turn)>1e-6:
        motion=search.candidate_motion(pose,aligned,0)
        if motion is None or not search.safe(motion): return None
        motion.reference=remaining[pivot].reference
        motion.requested_tracking=motion.tracking+.006
        head=partition(search,motion)
    # The stop may already be just beyond the exact vertex along the outgoing
    # line. Correct the measured cross-track offset over the shortest safe
    # part of that same straight, and leave every later block unchanged.
    for k in range(out,len(remaining)):
        b=remaining[k]
        if b.gear!=first.gear or b.reference!=first.reference: break
        if max(abs(np.remainder(b.poses[:,2]-heading+np.pi,2*np.pi)-np.pi))>.01: break
        motion=search.candidate_motion(aligned,b.poses[-1],b.gear)
        if motion is not None and search.safe(motion):
            old=np.vstack([part.poses[:,:2] for part in remaining[out:k+1]])
            gap=np.linalg.norm(motion.poses[:,None,:2]-old[None,:,:],axis=2)
            # The original vertex is covered by the entry pivot's booking.
            # Every new translating position must fit the tighter straight
            # booking regardless of how far down that straight we rejoin.
            if gap.min(axis=0).max()<=pivot_tube and gap.min(axis=1).max()<=first.tracking:
                motion.reference=first.reference
                motion.requested_tracking=motion.tracking+.006
                exit_blocks=partition(search,motion)
                if exit_blocks and exit_blocks[-1].cells[-1]==b.cells[-1]:
                    exit_blocks[-1].arrival=b.arrival
                    return head+exit_blocks+remaining[k+1:],k
        if b.arrival: break
    return None


def measured_seam(m,robot,pose,remaining):
    """Keep adjoining archived edges and the real rolling turn in sequence."""
    if not remaining or "measured" not in remaining[0].reference: return None
    gear=remaining[0].gear
    rev=remaining[0].reference[0]
    n=0
    for b in remaining:
        if (not b.reference or b.reference[0]!=rev or "measured" not in b.reference or
                b.gear!=gear or b.arrival): break
        n+=1
    if not n or not gear: return None
    search=RouteSearch(m,robot,pose,remaining[n-1].poses[-1])
    pivot=remaining[n] if n<len(remaining) else None
    if (pivot and not pivot.gear and "measured" in pivot.reference
            and math.dist(pose[:2],pivot.poses[0,:2])<=min(b.tracking for b in remaining[:n])
            and all(np.linalg.norm(b.poses[:,:2]-pose[:2],axis=1).max()<=b.tracking+search.grid.resolution
                    for b in remaining[:n])):
        j=n
        while (j+1<len(remaining) and not remaining[j].arrival and not remaining[j+1].gear
               and remaining[j+1].reference==pivot.reference):
            j+=1
        old=np.vstack([b.poses[:-1] for b in remaining[n:j+1]]+[remaining[j].poses[-1:]])
        dh=np.diff(np.unwrap(old[:,2]))
        if np.all(dh*dh[0]>0):
            h=old[:-1,2]+dh/2
            axes=np.column_stack((np.cos(h),np.sin(h)))
            per_yaw=np.diff(old[:,:2],axis=0)/dh[:,None]
            original=np.column_stack(((per_yaw*axes).sum(axis=1),
                                      (per_yaw*axes[:,::-1]*[-1,1]).sum(axis=1)))
            # Match the observed body-frame longitudinal/lateral motion per
            # radian of this actual turn; a geometric circle alone is insufficient.
            for k in range(j,n-1,-1):
                b=remaining[k]
                c=search.candidate_motion(pose,b.poses[-1],0)
                if c is None or not search.safe(c): continue
                angle=math.remainder(c.poses[-1,2]-pose[2],2*math.pi)
                if angle*dh[0]<=0: continue
                ah=(c.poses[1,2]+pose[2])/2
                axis=np.array([math.cos(ah),math.sin(ah)])
                lever=(c.poses[1,:2]-c.poses[0,:2])/math.remainder(c.poses[1,2]-pose[2],2*math.pi)
                effort=np.array([lever@axis,lever@(-axis[::-1]*[1,-1])])
                if np.any(effort<original.min(axis=0)) or np.any(effort>original.max(axis=0)): continue
                old_turn=np.vstack([b.poses[:,:2] for b in remaining[n:k+1]])
                gaps=np.linalg.norm(c.poses[:,None,:2]-old_turn[None,:,:],axis=2)
                if max(gaps.min(axis=0).max(),gaps.min(axis=1).max())>pivot.tracking: continue
                c.reference=pivot.reference
                c.requested_tracking=c.tracking+.006
                head=partition(search,c)
                if head and head[-1].cells[-1]==b.cells[-1]:
                    head[-1].arrival=b.arrival
                    return head+remaining[k+1:],k
    # At a drive-to-drive seam keep the physical gear while reconnecting to
    # the next piece of the same recorded corridor. Stop at the first feasible
    # rejoin and preserve the remainder's original revision and edge numbers.
    if n<2 or remaining[0].reference==remaining[n-1].reference: return None
    joined=stopped_rejoin(m,robot,pose,remaining[:n])
    if joined is None: return None
    head,k=joined
    if remaining[k].reference==remaining[0].reference: return None
    new_count=len(head)-(n-k-1)
    for b in head[:new_count]:
        near=min(remaining[:k+1],key=lambda old: np.linalg.norm(old.poses[:,:2]-b.poses[-1,:2],axis=1).min())
        b.reference=near.reference
    return head+remaining[n:],k
