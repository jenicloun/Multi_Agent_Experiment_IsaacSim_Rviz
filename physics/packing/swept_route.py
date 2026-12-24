"""Continuous differential-drive bookings over face-connected cells of the release grid."""
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
import math

import numpy as np

from planner import DIR
from cardinal_passage import corners, direction, follows_passage, passage


@dataclass
class Motion:
    poses: np.ndarray
    cells: list
    gear: int
    tracking: float
    duration: float
    bound: float
    passage: list = None


def crossed_cells(grid, poses):
    """Rasterise short chords at each crossed grid face. Corner-only connections are excluded."""
    points=grid.local(poses[:,:2])/grid.resolution
    indices=np.floor(points).astype(int)
    cells=[tuple(map(int,indices[0]))]
    for j in np.flatnonzero(np.any(np.diff(indices,axis=0),axis=1)):
        a,b=points[j:j+2]
        source,dest=indices[j:j+2]
        events=[]
        for axis in range(2):
            sign=int(np.sign(dest[axis]-source[axis]))
            if not sign: continue
            for k in range(source[axis],dest[axis],sign):
                edge=k+(sign>0)
                events.append(((edge-a[axis])/(b[axis]-a[axis]),axis,sign))
        events.sort()
        if any(abs(t-u)<1e-9 for (t,_,_),(u,_,_) in zip(events,events[1:])): return []
        cursor=list(cells[-1])
        for _,axis,sign in events:
            cursor[axis]+=sign
            cells.append(tuple(cursor))
    return cells


def sample_motion(a,b,gear,radius,speed,omega,tracking,grid,axle):
    a,b=np.asarray(a),np.asarray(b)
    delta=b[:2]-a[:2]
    length=np.linalg.norm(delta)
    angle=math.remainder(b[2]-a[2],2*math.pi)
    if not gear or length<1e-8:
        if abs(angle)<1e-7 and length>1e-7: return None
        u=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
        shift=np.linalg.solve(np.eye(2)-u,delta) if length>1e-8 else np.zeros(2)
        reach=radius+np.linalg.norm(shift)
        n=max(1,math.ceil(abs(angle)*reach/.012))
        poses=np.tile(a,(n+1,1))
        poses[:,2]=a[2]+np.linspace(0.,angle,n+1)
        cs=np.cos(poses[:,2]-a[2]);sn=np.sin(poses[:,2]-a[2])
        poses[:,:2]+=shift-np.column_stack((cs*shift[0]-sn*shift[1],sn*shift[0]+cs*shift[1]))
        return Motion(poses,crossed_cells(grid,poses),0,tracking,abs(angle)/omega,abs(angle)*reach/(2*n))
    f=np.array([math.cos(a[2]),math.sin(a[2])])*gear
    g=np.array([math.cos(b[2]),math.sin(b[2])])*gear
    # The longitudinal rolling axle is offset from base_link. Book the
    # base_link sweep of a tangent axle instead of assuming zero skid lever.
    delta=delta+axle*gear*(g-f)
    length=np.linalg.norm(delta)
    if min(delta@f,delta@g)<.15*length or abs(angle)>math.pi/2+.12: return None
    # Cubic Hermite tangent vectors; the quarter-circle factor matches the
    # tangent of a standard circular cubic at both ends.
    tangent=length*(1.+.17*abs(angle)/(math.pi/2))
    d0,d2=tangent*f,tangent*g
    d1=3*delta-d0-d2
    max_v=max(np.linalg.norm(d) for d in (d0,d1,d2))
    max_a=2*max(np.linalg.norm(d1-d0),np.linalg.norm(d2-d1))
    n=max(4,math.ceil(max_v/.016),math.ceil(abs(angle)/.04))
    t=np.linspace(0.,1.,n+1)[:,None]
    velocity=(1-t)**2*d0+2*t*(1-t)*d1+t**2*d2
    v=np.linalg.norm(velocity,axis=1)
    min_v=v.min()-max_a/(2*n)
    if min_v<=0: return None
    accel=2*((1-t)*(d1-d0)+t*(d2-d1))
    angular=(velocity[:,0]*accel[:,1]-velocity[:,1]*accel[:,0])/v**2
    if np.max(abs(angular)/v)>omega/(speed*.22): return None
    xy=a[:2]+t*d0+t**2*(d1-d0)+t**3*(d0-2*d1+d2)/3
    heading=np.unwrap(np.arctan2(gear*velocity[:,1],gear*velocity[:,0]))
    xy+=axle*(gear*f-np.column_stack((np.cos(heading),np.sin(heading))))
    poses=np.column_stack((xy,heading))
    bound=(max_v+(radius+abs(axle))*max_a/min_v)/(2*n)
    # Integrate both actuator limits over the same booked curve.
    seconds=np.maximum(v/speed,abs(angular)/omega)
    duration=float(np.maximum(seconds[:-1],seconds[1:]).sum()/n)
    return Motion(poses,crossed_cells(grid,poses),gear,tracking,duration,bound)


class RouteSearch:
    def __init__(self,mission,robot,start,goal,peer_cost=None):
        self.m,self.i=mission,robot
        self.env=mission.envelopes
        self.start,self.goal=tuple(start),tuple(goal)
        self.grid=mission.navigation_grid
        self.source=self.cell(start)
        self.dest=self.cell(goal)
        from path_conflicts import corridor
        self.guide=corridor(mission,robot,self.source,self.dest)
        self.pivot=np.asarray(self.env.forward.get("pivot_center_xy_m",[[0.,0.],[0.,0.]])[robot])
        self.offset=np.asarray(start[:2])+self.rotated_pivot(start[2])-mission.xy(self.source)
        self.peer_cost=peer_cost
        self.cargo=self.env.cargo[robot]
        self.hull=self.env.padded_hull(robot,self.cargo,0.)[0]
        self.radius=float(np.linalg.norm(self.hull,axis=1).max())
        self.v=mission.geometry[robot]["linear_limit_m_s"]
        self.w=mission.turn_speed(robot)
        self.gears=(1,-1) if robot==0 else (self.env.arm_drive_sign[robot],)
        self.rejected={}
        self.checked=0

    def cell(self,p):
        return self.m.snap(*p[:2],math.degrees(p[2]))

    def rotated_pivot(self,h):
        c,s=math.cos(h),math.sin(h)
        x,y=self.pivot
        return np.array((c*x-s*y,s*x+c*y))

    def anchor(self,s):
        if s==self.source: return self.start
        xy=self.m.xy(s)+self.offset-self.rotated_pivot(self.m.angle(s[2]))
        return (float(xy[0]),float(xy[1]),self.m.angle(s[2]))

    def candidate_motion(self,a,b,gear,source=None,goal=None):
        turning=abs(math.remainder(b[2]-a[2],2*math.pi))>.1
        tracking=self.env.forward["turn_tracking_m"][self.i] if turning else self.env.forward["line_tracking_m"]
        # At most half the measured short chassis dimension can round a corner.
        # The tighter tracking and obstacle margins still apply to the full sweep.
        max_offset=max(self.grid.resolution,float(np.ptp(self.hull[:,1]))*.5)
        source=self.cell(a)[:2] if source is None else source
        goal=self.cell(b)[:2] if goal is None else goal
        cells=passage(self.grid,self.m.occupied_cells,a,b,gear,source,goal)
        if cells is None: return None
        motion=sample_motion(a,b,gear,self.radius,self.v,self.w,tracking,self.grid,self.env.pivots[self.i])
        if motion is None or not motion.cells: return None
        if any(not (0<=x<self.grid.width and 0<=y<self.grid.height) or self.m.occupied_cells[y,x] for x,y in motion.cells): return None
        if not follows_passage(self.grid,cells,motion.poses,max_offset): return None
        motion.passage=cells
        return motion

    def safe(self,motion):
        p=motion.poses
        tracking=motion.tracking
        c,s=np.cos(p[:,2]),np.sin(p[:,2])
        rotation=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        projected=self.hull@rotation+p[:,None,:2]
        extra=tracking+motion.bound
        for region in (self.env.station_work,self.env.workspace[1-self.i]):
            if region is not None:
                lo=projected.min(axis=1)-extra-.07
                hi=projected.max(axis=1)+extra+.07
                if np.any(np.all((lo<=region[1])&(hi>=region[0]),axis=1)): return None
        if self.i==1 and self.env.crosses_table_passage(self.start[0],self.goal[0]):
            left,right,top=self.env.table_edges
            extent=self.env.passage["gate_extension_m"]+extra
            near=(projected[:,:,0].min(axis=1)<=right+extent)&(projected[:,:,0].max(axis=1)>=left-extent)
            if np.any(near) and projected[near,:,1].min()-extra<top+self.env.passage["minimum_gap_m"]:
                return None
        if self.m.dynamic:
            hits=self.m.observation_centers(tuple(self.m.dynamic))
            lo=projected.min(axis=1)-extra-self.grid.resolution/2
            hi=projected.max(axis=1)+extra+self.grid.resolution/2
            if any(np.any(np.all((pt>=lo)&(pt<=hi),axis=1)) for pt in hits): return None
        if not self.env.arc_clear(self.i,p[:,:2],p[:,2],0.,.032,self.cargo,tracking+motion.bound):
            self.rejected.setdefault("static_sweep",dict(start=p[0].tolist(),end=p[-1].tolist(),tracking_m=tracking,gear=motion.gear))
            return None
        return True

    def candidates(self,s):
        x,y,h=s
        dx,dy=DIR[h]
        # Step lengths and radii are expressed in the fixed physical grid.
        base_radius=max(2,round(self.v/self.w/self.grid.resolution))
        for gear in self.gears:
            for n in (1,base_radius,2*base_radius):
                yield (x+gear*n*dx,y+gear*n*dy,h),gear
            for sign in (-1,1):
                nh=(h+sign)%4
                ux,uy=DIR[nh]
                for n in (max(2,base_radius//2),base_radius,2*base_radius):
                    yield (x+gear*n*(dx+ux),y+gear*n*(dy+uy),nh),gear
                for side in (1,2):
                    n=base_radius*side
                    yield (x+gear*n*dx-sign*side*dy,y+gear*n*dy+sign*side*dx,h),gear
        for turn in (-1,1): yield (x,y,(h+turn)%4),0

    def close_approach(self):
        """Two gear changes are unnecessary if a direct dock connection fits."""
        a,b=self.start,self.goal
        if math.dist(a[:2],b[:2])>2*self.grid.resolution or abs(math.remainder(a[2]-b[2],2*math.pi))>.35:
            return None
        yaw=abs(math.remainder(b[2]-a[2],2*math.pi))
        if yaw>.01:
            pivot_end=np.asarray(a[:2])+self.rotated_pivot(a[2])-self.rotated_pivot(b[2])
            if math.dist(pivot_end,b[:2])<=.003:
                turn=self.candidate_motion(a,b,0)
                if turn is not None and self.safe(turn): return [turn]
        for g in self.gears:
            move=self.candidate_motion(a,b,g)
            if move is not None and self.safe(move): return [move]
        if len(self.gears)<2: return None
        # Generate feasible straight departures and tangent returns from this
        # measured pose, preserving the requested dock and full collision test.
        for n in range(2,1+math.ceil(max(self.radius,self.v/self.w)/self.grid.resolution)):
            options=[]
            for g in self.gears:
                length=n*self.grid.resolution*g
                midpoint=(a[0]+length*math.cos(a[2]),a[1]+length*math.sin(a[2]),a[2])
                first=self.candidate_motion(a,midpoint,g)
                second=self.candidate_motion(midpoint,b,-g)
                if first and second and self.safe(first) and self.safe(second):
                    p,d=self.edge_cost(first,0,None)
                    q,_=self.edge_cost(second,g,d)
                    options.append((p+q,[first,second]))
            if options: return min(options,key=lambda option:option[0])[1]
        return None

    def solve(self,limit=12000):
        # Try the measured skid centre first. Wheel feedback can also hold a
        # shorter lever when a turn close to a fixture needs more clearance.
        if self.guide is None:
            self.rejected["grid_corridor"]=(self.source,self.dest)
            return None
        direct=self.close_approach()
        if direct: return direct
        # A stopped follower can sit between nominal headings after braking.
        # Book a measured-pivot alignment before re-entering the lattice.
        nominal=self.m.angle(self.source[2])
        if abs(math.remainder(self.start[2]-nominal,2*math.pi))>.04:
            xy=np.asarray(self.start[:2])+self.rotated_pivot(self.start[2])-self.rotated_pivot(nominal)
            aligned=(*xy,nominal)
            turn=self.candidate_motion(self.start,aligned,0)
            if turn and self.safe(turn):
                continuation=RouteSearch(self.m,self.i,aligned,self.goal,self.peer_cost)
                suffix=continuation.solve(limit)
                if suffix is not None: return [turn,*suffix]
        natural=self.pivot.copy()
        for factor in ((1.,.5,.25,0.) if natural.any() else (1.,)):
            self.pivot=natural*factor
            self.offset=np.asarray(self.start[:2])+self.rotated_pivot(self.start[2])-self.m.xy(self.source)
            moves=self.search(limit)
            if moves is not None: return moves
        return None

    def edge_cost(self,move,last_gear,last_direction):
        gear=move.gear
        switch_cost=1.2 if last_gear and gear and gear!=last_gear else 0.
        increment=move.duration*(1.05 if self.i==0 and gear<0 else 1.)+switch_cost
        incoming_direction=direction(move.passage,True)
        outgoing_direction=direction(move.passage,False)
        bends=max(0,len(corners(move.passage))-2)
        if incoming_direction is not None and last_direction is not None:
            bends+=min((incoming_direction-last_direction)%4,(last_direction-incoming_direction)%4)
        radians=np.abs((np.diff(move.poses[:,2])+math.pi)%(2*math.pi)-math.pi).sum()
        increment+=(bends*math.pi/2+.4*radians)/self.w
        if self.peer_cost is not None:
            penalty=max(self.peer_cost[cy,cx] for cx,cy in move.cells)
            increment+=move.duration*penalty
        if self.i in getattr(self.m,"reference_distance",{}):
            distance=self.m.reference_distance[self.i]
            increment+=.25*move.duration*min(1.,max(distance[y,x] for x,y in move.cells)*self.grid.resolution)
        if not gear: increment+=1.5
        return increment,outgoing_direction if outgoing_direction is not None else last_direction

    def search(self,limit):
        # Defer expensive articulated sweep checks until an edge can actually
        # improve the best path. Every edge in the returned path was checked.
        serial=count()
        initial=(self.source,0,None)
        queue=[(0.,next(serial),0.,initial,None,None)]
        accepted={}
        parents={}
        motion_cache={}
        safe_cache={}
        terminal=object()
        while queue and self.checked<limit:
            if self.checked%64==0 and getattr(self.m,"search_cancelled",None) and self.m.search_cancelled():
                from concurrent.futures import CancelledError
                raise CancelledError
            _,_,cost,node,previous,incoming=heappop(queue)
            if node is terminal:
                moves=[incoming]
                while previous!=initial:
                    previous,move=parents[previous]
                    moves.append(move)
                return list(reversed(moves))
            if cost>=accepted.get(node,math.inf): continue
            if previous is not None:
                if incoming not in safe_cache:
                    safe_cache[incoming]=self.safe(motion_cache[incoming])
                if not safe_cache[incoming]: continue
                parents[node]=(previous,motion_cache[incoming])
            accepted[node]=cost
            state,last_gear,last_direction=node
            a=self.anchor(state)
            self.checked+=1
            if math.dist(a[:2],self.goal[:2])<self.grid.resolution*12 and state[2]==self.dest[2]:
                for gear in self.gears:
                    end=self.candidate_motion(a,self.goal,gear,state[:2],self.dest[:2])
                    # A short S-bend at the berth demands a rapid wheel-speed
                    # reversal. Approach the target from farther back when the
                    # measured skid steer needs room to change curvature.
                    excursion=(max(abs(np.unwrap(end.poses[:,2])-end.poses[0,2]))
                               if end is not None else 0.)
                    settled=(self.i!=0 or excursion<.04 or math.dist(a[:2],self.goal[:2])>=self.v/self.w)
                    if end is not None and settled and self.safe(end):
                        price,_=self.edge_cost(end,last_gear,last_direction)
                        heappush(queue,(cost+price,next(serial),cost+price,terminal,node,end))
            for q,gear in self.candidates(state):
                x,y,_=q
                if not (0<=x<self.grid.width and 0<=y<self.grid.height) or self.m.occupied_cells[y,x]: continue
                key=state,q,gear
                if key not in motion_cache: motion_cache[key]=self.candidate_motion(a,self.anchor(q),gear,state[:2],q[:2])
                move=motion_cache[key]
                if move is None or safe_cache.get(key) is False: continue
                increment,new_direction=self.edge_cost(move,last_gear,last_direction)
                new=cost+increment
                target=(q,gear or last_gear,new_direction)
                if new>=accepted.get(target,math.inf): continue
                qpose=self.anchor(q)
                lower=max(math.dist(qpose[:2],self.goal[:2])/self.v,
                          abs(math.remainder(qpose[2]-self.goal[2],2*math.pi))/self.w)
                # Prefer the original cell route. Leave its centreline when a
                # full-body turn or a fixed dock connector requires more space.
                deviation=self.guide[1][y,x]
                heappush(queue,(new+1.8*lower+deviation/self.v,next(serial),new,target,node,key))
        return None
