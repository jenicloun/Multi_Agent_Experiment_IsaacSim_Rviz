"""Straight wheel commands and stationary pivots on one CBS route per leg.

Only archived CBS corridor axes seed this search. No measured drive, wheel
log, spline, or cached docking motion is an input to the spatial search.
"""
from collections import Counter
import itertools
import math
import os

import numpy as np

from assets import CFG,EXACT
from swept_route import crossed_cells,Motion


def enabled():
    return bool(EXACT and CFG.get("corridor_passages") and os.getenv("PACKING_TRIAL","all")=="all")


def wrap(angle):
    return math.remainder(angle,2*math.pi)


def vertices(route):
    """Retain each primitive's endpoints, including both yaws of a turn."""
    if not route:return []
    out=[route[0].poses[0].tolist()]
    for _,part in itertools.groupby(route,key=lambda b:b.reference):
        last=list(part)[-1]
        out.append(last.poses[-1].tolist())
    return out


def vertices_join(previous,route):
    """Preserve completed edges on rebooking. No measured pose is drawn."""
    new=vertices(route)
    if not previous or len(new)<2:return new
    p=np.asarray(new[0])
    for j in range(len(previous)-2,-1,-1):
        a,b=(np.array(x) for x in previous[j:j+2])
        vec=b[:2]-a[:2]
        if np.linalg.norm(vec)>1.e-7:
            t=(p[:2]-a[:2])@vec/(vec@vec)
            if (t<-.00001 or t>1.00001 or np.linalg.norm(a[:2]+t*vec-p[:2])>1.e-6
                    or abs(wrap(a[2]-p[2]))>1.e-6):continue
        else:
            if np.linalg.norm(p[:2]-a[:2])>1.e-6:continue
            if abs(wrap(p[2]-a[2]))+abs(wrap(b[2]-p[2]))>abs(wrap(b[2]-a[2]))+1.e-6:continue
        if math.dist(new[1][:2],b[:2])<1.e-6 and abs(wrap(new[1][2]-b[2]))<1.e-6:
            return previous[:j+1]+new[1:]
        prefix=previous[:j+1]
        if math.dist(a[:2],p[:2])<1.e-6 and abs(wrap(a[2]-p[2]))<1.e-6:prefix=prefix[:-1]
        return prefix+new
    raise ValueError("CBS 재예약 경로의 이전 꼭짓점과 연결 불일치")


def renew(m,i,pose,prior,hull,dock):
    """Re-certify a measured stop on its current edge without a catch-up curve."""
    from dataclasses import replace
    from swept_execution import body_error
    from swept_schedule import build_blocks
    from swept_route import RouteSearch
    limit=next((k for k,b in enumerate(prior) if b.reference!=prior[0].reference),len(prior))
    error,skip,j=min((body_error(b,pose,hull)[0],k,body_error(b,pose,hull)[1])
                     for k,b in enumerate(prior[:limit]))
    first=prior[skip]
    p=first.poses[min(j,len(first.poses)-2):]
    first=replace(first,poses=p,cells=tuple(crossed_cells(m.navigation_grid,p)))
    plan=RouteSearch(m,i,p[0],prior[-1].poses[-1])
    if not plan.env.valid(i,*pose,.032,plan.cargo,refine_pixels=True) or not plan.env.observed_clear(i,pose,pose):
        raise ValueError(f"{dock} 실측 정지 점유 충돌 {pose}")
    if error>first.tracking+.006:
        raise ValueError(f"{dock} 정지 후 계획선 이탈 {error:.5f} m · 기준 {p[0].tolist()} · 실측 {pose}")
    def valid(block):
        move=Motion(block.poses,block.cells,block.gear,block.tracking,0.,block.margin)
        return plan.safe(move) and all(plan.env.observed_clear(i,q,q) for q in block.poses)
    route=[first,*prior[skip+1:]]
    refreshed=[]
    for k,b in enumerate(route):
        if k==0 and error>b.tracking:
            # Only this stopped block, only after a measured clearance test.
            # The caller recomputes the full two-body CBS reservation.
            b=replace(b,tracking=math.ceil(1000*error+2)*.001)
        if not valid(b):
            # Keep the old straight to the next unpassed vertex. Only the
            # untraversed suffix can be replanned at a different angle.
            cut=next((n for n,r in enumerate(route) if r.reference==b.reference),0)
            if cut==0:
                raise ValueError(f"{dock} 현재 꼭짓점 구간 정지 점유 재검사 실패 {b.reference} · {pose}")
            updated=build_blocks(m,i,route[cut].poses[0],[dock])
            return refreshed[:cut]+[replace(r,reference=(*r.reference,"renew")) for r in updated],skip
        refreshed.append(b)
    return refreshed,skip


def axis_guides(i,dock):
    """Recover the long, valid straight axes in the selected archive revisions."""
    axes=[Counter(),Counter()]
    revisions=EXACT["trip_revisions"][i][dock]
    splice=EXACT.get("revision_transitions",{}).get(dock)
    for rev in revisions:
        row=EXACT["plans"][rev-1]["paths"][i]
        if splice:
            if rev==splice["from"]:row=row[:splice["through_vertex"]+1]
            elif rev==splice["to"]:row=row[splice["resume_edge"]:]
        for a,b in zip(row,row[1:]):
            length=math.dist(a[:2],b[:2])
            for axis in (0,1):
                if length>.001 and abs(a[axis]-b[axis])<1.e-6: axes[axis][a[axis]]+=length
    return [[float(k) for k,_ in counter.most_common()] for counter in axes]


def simplify(points):
    out=[]
    for p in points:
        p=np.asarray(p,dtype=float)[:2]
        if out and math.dist(out[-1],p)<1.e-7:continue
        if len(out)>=2:
            u,v=out[-1]-out[-2],p-out[-1]
            if abs(u[0]*v[1]-u[1]*v[0])<1.e-8 and u@v>0:out.pop()
        out.append(p)
    return out


def checked(planner,a,b,gear,*,tracking=None):
    """Book samples of exactly a straight segment or a fixed-centre turn."""
    distance=math.dist(a[:2],b[:2])
    angle=wrap(b[2]-a[2])
    if not gear and distance>1.e-8:raise ValueError("회전 중심 불일치")
    if gear:
        delta=np.subtract(b[:2],a[:2])
        axis=np.array([math.cos(a[2]),math.sin(a[2])])
        if abs(angle)>1.e-8 or abs(delta@[-axis[1],axis[0]])>1.e-8 or gear*(axis@delta)<=0:
            raise ValueError("예약 직선의 방향·기어 불일치")
    extent=distance+planner.radius*abs(angle)
    n=max(1,math.ceil(extent/.009))
    p=np.linspace(a,[b[0],b[1],a[2]+angle],n+1)
    cells=crossed_cells(planner.grid,p)
    if not cells or any(not (0<=x<planner.grid.width and 0<=y<planner.grid.height)
                        or planner.m.occupied_cells[y,x] for x,y in cells):
        return None
    # Reject a wall-blocked end pose before doing the full swept-volume query.
    if gear and distance>1. and not planner.env.arc_clear(
            planner.i,p[[0,-1],:2],p[[0,-1],2],0.,.032,planner.cargo,
            (.012 if tracking is None else tracking)+extent/(2*n)):
        return None
    route=Motion(p,cells,gear,0.,max(distance/planner.v,abs(angle)/planner.w),extent/(2*n),cells)
    if tracking is not None:
        route.tracking=tracking
        return route if planner.safe(route) else None
    # A tight end pivot can invalidate a half-turn. Check a lower bound
    # once before refining its available tracking budget.
    route.tracking=.012
    if not planner.safe(route):return None
    for pad in (.045,.032,.024,.022,.020,.016):
        route.tracking=pad
        if planner.safe(route):return route
    route.tracking=.012
    return route


class VertexSearch:
    def __init__(self,planner,dock):
        self.p=planner
        self.dock=dock
        self.axes=axis_guides(planner.i,dock)
        self.revisions=EXACT["trip_revisions"][planner.i][dock]
        self.cache={}
        self.missed=Counter()
        self.witness=[]
        self.seen=set()

    def motion(self,a,b,gear):
        key=tuple(np.r_[a,b,gear].round(7))
        if key not in self.cache:
            move=checked(self.p,a,b,gear)
            if move is None:
                self.missed["turn" if gear==0 else "drive"]+=1
                if len(self.witness)<5:
                    self.witness.append(dict(start=np.round(a,4).tolist(),end=np.round(b,4).tolist(),gear=gear))
            self.cache[key]=move
        return self.cache[key]

    def connect(self,points):
        """Dynamic programming over forward/reverse choices at true vertices."""
        xy=simplify(points)
        key=tuple(tuple(p.round(6)) for p in xy)
        if key in self.seen:return None
        self.seen.add(key)
        routes=[(0.,tuple(self.p.start),0,[])]
        for a,b in zip(xy,xy[1:]):
            theta=math.atan2(*(b-a)[::-1])
            candidates=[]
            for gear in self.p.gears:
                h=wrap(theta+(math.pi if gear<0 else 0.))
                begin=(*a,h)
                end=(*b,h)
                paths=[]
                for cost,pose,old,parts in routes:
                    turn=abs(wrap(h-pose[2]))
                    if turn<1.e-6:entry=[]
                    else:
                        rotation=self.motion(pose,begin,0)
                        if rotation is None:continue
                        entry=[rotation]
                    straight=self.motion(begin,end,gear)
                    if straight is None:continue
                    penalty=.4*bool(entry)+.6*bool(old and old!=gear)
                    if not self.p.i and gear<0:penalty+=straight.duration*.12
                    total=cost+turn/self.p.w+straight.duration+penalty
                    paths.append((total,end,gear,parts+entry+[straight]))
                if paths:candidates.append(min(paths,key=lambda r:r[0]))
            routes=candidates
            if not routes:return None
        options=[]
        for cost,pose,gear,parts in routes:
            angle=abs(wrap(self.p.goal[2]-pose[2]))
            if angle>1.e-6:
                turn=self.motion(pose,self.p.goal,0)
                if turn is None:continue
                parts=parts+[turn]
                cost+=turn.duration+.4
            if parts:options.append((cost,parts))
        return min(options,key=lambda r:r[0]) if options else None

    def corridors(self,offsets=(0,)):
        a,b=self.p.start[:2],self.p.goal[:2]
        x,y=a
        u,v=b
        xs,ys=self.axes
        pitch=self.p.grid.resolution
        if min(abs(x-u),abs(y-v))<1.e-6:yield [a,b]
        # Extend archived rails to the measured start and the current dock,
        # never the diagonal of an old wheel connector.
        for offset in offsets:
            for row in ys:
                z=row+offset*pitch
                if z<=max(y,v)+pitch:continue
                if abs(math.sin(self.p.start[2]))>.707:
                    yield [a,(x,z),(u,z),b]
                for col in xs:
                    if not min(x,u)<col<max(x,u):continue
                    yield [a,(col,y),(col,z),(u,z),b]
                if not self.p.i:
                    for col,other in itertools.permutations(xs,2):
                        if not 0<(col-x)/(u-x)<(other-x)/(u-x)<1:continue
                        yield [a,(col,y),(col,z),(other,z),(other,v),b]
            if offset==0:
                yield [a,(x,v),b]
                yield [a,(u,y),b]

    def dock_candidates(self):
        # Along the far wall a loaded front may need to turn one or more
        # cell faces before the goal column. The incoming segment is a new
        # booked straight. Its endpoint is the unchanged manipulation pose.
        a,b=self.p.start[:2],self.p.goal[:2]
        pitch=self.p.grid.resolution
        sign=math.copysign(1.,b[0]-a[0])
        xs,ys=self.axes
        if self.p.i:
            for j in range(1,math.ceil(self.p.radius/pitch)+1):
                for row in ys:
                    x=b[0]-sign*j*pitch
                    if abs(math.sin(self.p.start[2]))>.707:
                        yield [a,(a[0],row),(x,row),b]
                    else:
                        for col in xs:
                            if 0<(col-a[0])/(x-a[0])<1:
                                yield [a,(col,a[1]),(col,row),(x,row),b]
            return
        # Find the nearest row on which the measured body can physically
        # reverse its heading. Never move the scene, snap the start, reduce
        # the static clearance or replace an edge with an execution arc.
        span=abs(b[0]-a[0])
        middle=(a[0]+b[0])/2.
        probe=np.linspace(0.,2*math.pi,361)
        p=self.p
        def turn_row(x,y,pad):
            # Search a free band, then refine its lower boundary to 1/10 cell.
            def available(j):
                z=y+j*pitch/10
                return p.env.arc_clear(p.i,np.tile([x,z],(len(probe),1)),probe,0.,.032,
                                       p.cargo,pad+.005)
            for j in range(0,math.ceil(p.radius*10/pitch)+1,10):
                if not available(j):continue
                lo,hi=max(0,j-9),j
                while lo<hi:
                    mid=(lo+hi)//2
                    if available(mid):hi=mid
                    else:lo=mid+1
                return y+lo*pitch/10
        def connectors(q,x,z):
            length=abs(x-q[0])
            yield [q,(x,z)]
            # Branch over the allowable rotation and the number of grid
            # faces to the first intermediate pivot, nearest the midpoint first.
            limit=math.degrees(math.atan2(z-q[1],length))
            headings=sorted(range(1,1+int(limit)),key=lambda v:abs(v-.70*limit))
            steps=sorted(range(2,int(length/pitch)-1),key=lambda n:abs(n*pitch-length/2))
            for deg in headings:
                for d in steps:
                    h=d*pitch*math.tan(math.radians(deg))
                    yield [q,(q[0]+math.copysign(d*pitch,x-q[0]),q[1]+h),(x,z)]
        if span<4*p.radius:
            for pad in (.024,.016,.012):
                z=turn_row(middle,max(a[1],b[1]),pad)
                if z is None:continue
                # Both sides use the same angle and distance search, but
                # their endpoints and full sweeps are evaluated separately.
                for left,right in zip(connectors(a,middle,z),connectors(b,middle,z)):
                    yield left+right[-2::-1]
        elif len(xs)>=2:
            # Retain the long reference cross-aisle. Offset an obstructed turn
            # column towards the open aisle, one map cell at a time.
            columns=sorted((x for x in xs if (x-a[0])*(x-b[0])<0),
                           key=lambda x:abs(x-a[0]))
            if len(columns)<2:return
            for row in ys:
                if row<=max(a[1],b[1])+pitch:continue
                for pad in (.032,.024,.016):
                    sides=[]
                    for q,col,direction in [(a,columns[0],sign),(b,columns[-1],-sign)]:
                        options=[]
                        # This is a candidate height, not an occupancy
                        # certificate. All selected pivots are subsequently
                        # checked for their true angle at the exact column.
                        z=None
                        for j in range(math.ceil(span/(2*pitch))):
                            x=col+direction*pitch*j
                            if abs(x-q[0])>=span/2:break
                            if z is None:z=turn_row(x,q[1],pad)
                            if z is None or z>=row:continue
                            h=math.atan2(z-q[1],x-q[0])
                            gear=1 if math.cos(h)>0 else -1
                            h=wrap(h+(math.pi if gear<0 else 0.))
                            dock_yaw=p.start[2] if q is a else p.goal[2]
                            enter=min((h,wrap(h+math.pi)),key=lambda r:abs(wrap(r-dock_yaw)))
                            # The docking orientation is constrained. Test
                            # the most wall-exposed endpoint before the rest
                            # of the sweep, then check the entire turn.
                            if not p.env.arc_clear(p.i,np.array([q]),np.array([enter]),0.,.032,
                                                   p.cargo,pad):continue
                            turn=self.motion((*q,dock_yaw),(*q,enter),0)
                            if not turn or turn.tracking<pad:continue
                            line=self.motion((*q,h),(x,z,h),gear)
                            if line and line.tracking>=pad:
                                options.append([q,(x,z),(x,row)])
                                if len(options)>=2:break
                        sides.append(options)
                    for left,right in itertools.product(*sides):
                        yield left+right[::-1]

    def solve(self):
        # Prefer the archive axes. Neighbouring rows are considered only
        # when the corresponding pivot or a straight sweep is obstructed.
        for points in self.corridors():
            candidate=self.connect(points)
            if candidate:
                return self.label(candidate[1])
        viable=[]
        for points in self.dock_candidates():
            candidate=self.connect(points)
            if not candidate:continue
            cost,parts=candidate
            clearance=min(move.tracking for move in parts)
            penalty=0.
            if self.p.guide is not None:
                distance=self.p.guide[1]
                penalty=sum(distance[y,x] for move in parts for x,y in move.cells)*self.p.grid.resolution
            viable.append((cost+penalty-30.*clearance,parts))
            # A few millimetres of measured pose uncertainty must not cause
            # an exhaustive search for a nominal 24 mm tracking envelope.
            # Each candidate is booked at the actual certified width.
            if clearance>=.022 or len(viable)>=3:break
        if viable:return self.label(min(viable,key=lambda q:q[0])[1])
        for points in self.corridors((1,-1,2,-2,3,-3,4,-4,5,-5,6,-6)):
            candidate=self.connect(points)
            if candidate:return self.label(candidate[1])
        raise ValueError(f"{self.dock} 직선·제자리 회전 후보 소진 {dict(self.missed)} · {self.witness}")

    def label(self,moves):
        from copy import copy
        out=[]
        for index,m in enumerate(moves):
            m=copy(m)
            m.reference=(self.revisions[0],index,"vertex",self.dock)
            out.append(m)
        return out
