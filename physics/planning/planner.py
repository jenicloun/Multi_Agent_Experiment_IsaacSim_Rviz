"""이기종 원판의 연속 이동 구간을 예약하는 시간 확장 A*와 CBS."""
from functools import lru_cache
from heapq import heappop, heappush
from itertools import count
import math
import json
from pathlib import Path
import sys
import time
from concurrent.futures import CancelledError

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from warehouse_map_values import read_warehouse_map

NAMES = ("husky_panda", "jackal_piper")
DIR = ((1,0), (0,1), (-1,0), (0,-1))


def point_segment(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = dx*dx+dy*dy
    u = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length)) if length else 0.
    return math.hypot(p[0]-a[0]-u*dx, p[1]-a[1]-u*dy)


def separation(a,b,c,d):
    def cross(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    if cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0:
        return 0.
    return min(point_segment(a,c,d),point_segment(b,c,d),point_segment(c,a,b),point_segment(d,a,b))


class Mission:
    """배포본에 포함된 복도 지도와 관절 모델로 Isaac Sim 포장 임무를 준비한다."""

    def __init__(self):
        self.cfg = yaml.safe_load((ROOT/"planning/mission.yaml").read_text())
        self.articulated = True
        from map_release import current_run
        self.run=current_run()
        self.holds = {}
        self.delivered_by = {}
        self.departures = {}
        self.model_dir=ROOT/"models"
        self.release=json.loads((ROOT/"workcell"/"map.json").read_text())
        self.version=self.release["version"]
        bundle=ROOT/"workcell"
        self.scene=bundle/self.release["paths"]["scene"]
        self.map_yaml=bundle/self.release["paths"]["map_yaml"]
        self.mesh=bundle/self.release["paths"]["mesh"]
        self.case=dict(factory=True,grid_m=.25)
        self.grid = self.case.get("grid_m", self.cfg["grid_m"])
        self.models, self.specs, self.geometry, self.body = [], [], [], []
        for name in NAMES:
            model=yaml.safe_load((self.model_dir/name/"profile.yaml").read_text())
            spec=yaml.safe_load((self.model_dir/name/"mounts.yaml").read_text())
            self.models.append(model)
            self.specs.append(spec)
            drive = yaml.safe_load((self.model_dir/name/"drive.yaml").read_text())
            self.geometry.append(drive)
            self.body.append(max(math.hypot(*p) for p in model["footprint"]))
            if self.cfg["slot_s"] < max(self.grid/drive["linear_limit_m_s"], math.pi/2/drive["angular_limit_rad_s"]):
                raise ValueError("slot_s가 구동 한계보다 짧습니다.")
        self.radii = [r+self.cfg["tracking_margin_m"] for r in self.body]
        self.map = read_warehouse_map(self.map_yaml)
        self.res = self.map.config["resolution"]
        self.walls = []
        self.navigation_grid=None
        self.grid_origin=(0.,0.)
        if self.run:
            # Anchor the planner near the median free-cell center so a narrow aisle
            # can have a central row even when the Nav2 origin lies outside the walls.
            rows,cols=np.nonzero(self.map.occupied==0)
            if not len(rows): raise ValueError("지도 안에 주행 가능한 셀이 없습니다")
            ox,oy,yaw=self.map.config["origin"]
            lx=(np.median(cols)+.5)*self.res
            ly=(self.map.occupied.shape[0]-.5-np.median(rows))*self.res
            self.grid_origin=((ox+math.cos(yaw)*lx-math.sin(yaw)*ly)%self.grid,
                              (oy+math.sin(yaw)*lx+math.cos(yaw)*ly)%self.grid)
            from packing_layout import configure
            configure(self)
        self.starts = [tuple(self.case[n]["start"]) for n in NAMES]
        self.goals = [self.snap(*self.case[n]["goal"]) for n in NAMES]
        for n,s in zip(NAMES,self.goals):
            x,y,h = self.case[n]["goal"]
            if math.dist((x,y),self.xy(s))>1e-6 or abs(math.remainder(h-math.degrees(self.angle(s[2])),360))>1e-6:
                raise ValueError("목표는 계획 격자와 90도 방향에 정렬해야 합니다.")
        self.dynamic = set()
        self.delivered = []
        self.approach=set()
        self.cell = self.grid if self.navigation_grid else self.cfg["dynamic_cell_m"]
        self.walls = list(self.case.get("articulated_walls",self.case.get("walls",[])))

    def xy(self,s):
        if getattr(self,"navigation_grid",None): return tuple(self.navigation_grid.centers(s[:2]))
        return (s[0]*self.grid+self.grid_origin[0],s[1]*self.grid+self.grid_origin[1])

    def position(self,i,s):
        return tuple(self.holds[i][:2]) if i in self.holds else self.xy(s)

    def clear_for(self,i,a,b):
        r=self.radii[i]
        # While unloading, the owner's fingers are intentionally in contact with its carton.
        # A stationary owner remains reserved. All other vehicles must clear the carton.
        if i in self.holds:
            return a==b and self.static_edge(a,b,r)
        if i not in self.departures or i not in self.delivered_by:
            return self.clear(a,b,r)
        x,y,size=self.delivered_by[i]
        if math.dist(a,(x,y))>r+size:
            return self.clear(a,b,r)
        # Permit only a straight retreat along the dock axis after the arm has stowed.
        # Distance to the delivered carton must increase monotonically throughout.
        yaw=self.departures[i]
        dx,dy=b[0]-a[0],b[1]-a[1]
        if abs(-math.sin(yaw)*dx+math.cos(yaw)*dy)>.012 or (a[0]-x)*dx+(a[1]-y)*dy<-.00001:
            return False
        return (self.static_edge(a,b,r) and all(k==i or point_segment((u,v),a,b)>r+s
                for k,(u,v,s) in self.delivered_by.items()) and all(
                point_segment(self.observation_centers((j,k)),a,b)>r+self.cell/math.sqrt(2) for j,k in self.dynamic))

    def angle(self,heading):
        grid=getattr(self,"navigation_grid",None)
        return (grid.origin[2] if grid else 0.)+heading*math.pi/2

    def turn_speed(self,robot):
        limit=self.geometry[robot]["angular_limit_rad_s"]
        return min(limit,.30 if self.envelopes.cell_grid else .35)

    def grid_pose(self,s):
        return (*self.xy(s),self.angle(s[2]))

    def observation_centers(self,indices):
        grid=getattr(self,"navigation_grid",None)
        ij=np.asarray(indices)
        return grid.centers(ij) if grid else (ij+.5)*self.cell

    def snap(self,x,y,degrees):
        if getattr(self,"navigation_grid",None):
            i,j=self.navigation_grid.indices((x,y))
            return int(i),int(j),round((math.radians(degrees)-self.angle(0))/(math.pi/2))%4
        return round((x-self.grid_origin[0])/self.grid),round((y-self.grid_origin[1])/self.grid),round(degrees/90)%4

    @lru_cache(maxsize=65536)
    def static_disk(self,i,j,r):
        # Conservative raster test in image coordinates including cell and query-point quantization.
        n = math.ceil(r/self.res+1.42)
        occ=self.map.occupied
        if i<n or j<n or i+n>=occ.shape[1] or j+n>=occ.shape[0]:
            return False
        ys,xs=np.nonzero(occ[j-n:j+n+1,i-n:i+n+1]!=0)
        return not np.any((ys-n)**2+(xs-n)**2 <= (r/self.res+math.sqrt(2))**2)

    @lru_cache(maxsize=65536)
    def static_edge(self,a,b,r):
        steps=max(1,math.ceil(math.dist(a,b)/.10))
        pad=math.dist(a,b)/(2*steps)
        for k in range(steps+1):
            u=k/steps
            x,y=(a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]))
            if not self.static_disk(*self.map.pixel(x,y),r+pad):
                return False
            if any(math.hypot(max(abs(x-cx)-w/2,0),max(abs(y-cy)-h/2,0))<=r+pad
                   for cx,cy,w,h in self.walls):
                return False
        return True

    def clear(self,a,b,r):
        return self.static_edge(a,b,r) and all(point_segment((x,y),a,b)>r+radius for x,y,radius in self.delivered) and all(
            point_segment(self.observation_centers((i,j)),a,b)>r+self.cell/math.sqrt(2)
            for i,j in self.dynamic)


class SearchLimit(Exception):
    pass


def low_level(m, robot, start, forbidden, reserved=None):
    env=getattr(m,"envelopes",None)
    cursor=getattr(env,"initial_egress_cell",None) if robot==1 else None
    if cursor is None or robot in m.holds or start==m.goals[robot]:
        return _low_level(m,robot,start,forbidden,reserved,None)
    if cursor!=start: return None
    if env.full_navigation and cursor==env.initial_egress_origin:
        path=_low_level(m,robot,start,forbidden,reserved,None)
        if path is not None: return path
    for stage in env.egress_stages(start):
        path=_low_level(m,robot,start,forbidden,reserved,stage)
        if path is not None: return path
    return None


def _low_level(m, robot, start, forbidden, reserved, stage):
    if robot in m.holds:
        return None if any(a==b==start[:2] for _,a,b in forbidden) else [start]
    goal=m.goals[robot]
    dock=robot in m.approach and not m.case.get("packing")
    gx,gy=DIR[goal[2]]
    entry=(goal[0]-gx,goal[1]-gy,goal[2])
    radius=m.radii[robot]
    horizon=m.cfg["horizon"]
    if not m.clear_for(robot,m.xy(goal),m.xy(goal)):
        return None
    if m.case.get("packing") and getattr(m.envelopes,"cell_grid",False):
        # A path reserves its terminal pose indefinitely. A goal occupied by the
        # station arm cannot open at a later CBS time step in this snapshot.
        # Return to the joint scheduler so it can grant a checked approach prefix.
        terminal=m.grid_pose(goal)
        if not m.envelopes.observed_clear(robot,terminal,terminal):
            return None
    # Earliest time after which indefinite goal occupancy is legal.
    hold_after=max((t+1 for t,a,b in forbidden if a==b==goal[:2]), default=0)
    @lru_cache(maxsize=None)
    def compatible(t,a,b):
        if hasattr(m,"envelopes") and 1-robot in m.holds:
            # The stationary peer's measured footprint is reserved at every time step.
            edges=[(a,b),(a,a)]
            return not m.envelopes.grid_clash(edges if robot==0 else edges[::-1])
        if reserved is None:
            return True
        p,q=reserved[min(t,len(reserved)-1)],reserved[min(t+1,len(reserved)-1)]
        if hasattr(m,"envelopes"):
            edges=[(a,b),(p,q)]
            return not m.envelopes.grid_clash(edges if robot==0 else edges[::-1])
        return separation(m.xy(a),m.xy(b),m.position(1-robot,p),m.position(1-robot,q))>sum(m.radii)
    if reserved:
        if not compatible(len(reserved),goal,goal):
            return None
        hold_after=max(hold_after,max((t+1 for t in range(len(reserved))
            if not compatible(t,goal,goal)),default=0))
    recovery=getattr(m,"dock_reentries",{}).get(robot)
    if recovery and start==goal==recovery[0]:
        from dock_reentry import reenter
        last_change=max(len(reserved or ()),max((t+1 for t,_,_ in forbidden),default=0))
        return reenter(m,robot,goal,recovery[1],forbidden,compatible,hold_after,last_change,recovery[2])
    queue=[]
    @lru_cache(maxsize=None)
    def rank(s):
        if hasattr(m,"envelopes"):
            x,y=s[:2]
            gx,gy=goal[:2]
            turns=min((s[2]-goal[2])%4,(goal[2]-s[2])%4)
            if getattr(m.envelopes,"forward",None):
                span=max(1,2*max(m.envelopes.forward_radii),2*round(max(abs(m.envelopes.drive_axle(robot,sign)) for sign in (-1,1))/m.grid))
                return max(turns,math.ceil((abs(gx-x)+abs(gy-y))/span))
            if robot==0 and getattr(m,"cardinal_cbs",False):
                turns=min(turns,1)
                span=max(1,int(m.envelopes.turn_axle(0)/m.grid))
                return max(turns,math.ceil((abs(gx-x)+abs(gy-y))/span))
            return abs(gx-x)+abs(gy-y)+turns
        dx,dy=goal[0]-s[0],goal[1]-s[1]
        heads=([0 if dx>0 else 2] if dx else [])+([1 if dy>0 else 3] if dy else [])
        def turns(seq):
            return sum(min((a-b)%4,(b-a)%4) for a,b in zip(seq,seq[1:]))
        rotations=min(turns([s[2],*order,goal[2]]) for order in (heads,heads[::-1]))
        if hasattr(m,"packing_step"):
            rotations=0
        return abs(dx)+abs(dy)+rotations
    lane=m.envelopes.lanes[robot] if hasattr(m,"envelopes") else None
    forward_only=bool(getattr(getattr(m,"envelopes",None),"forward",None))
    drive_turns=forward_only or robot==0 and getattr(m,"cardinal_cbs",False)
    quarter_cost=getattr(m,"quarter_turn_cost",0)
    if drive_turns:
        drive=m.geometry[robot]
        turn_speed=m.turn_speed(robot) if forward_only else drive["angular_limit_rad_s"]
        quarter_cost=max(1,round(math.pi/2*drive["linear_limit_m_s"]/(turn_speed*m.grid)))
        if forward_only and m.envelopes.cell_grid:
            measured=m.envelopes.edge_rates[robot].get(("pivot",m.envelopes.cargo[robot] is not None),())
            if measured: quarter_cost=math.ceil(quarter_cost*max(1.,float(np.median(measured))))
    lower_bound=None
    if forward_only:
        from forward_drive import lattice_bound,turn_cost
        lower_bound=lattice_bound(m,robot,goal,quarter_cost)
        if not math.isfinite(lower_bound.get(start,math.inf)): return None
    @lru_cache(maxsize=None)
    def remaining_cost(state):
        if lower_bound is not None: return lower_bound.get(state,math.inf)
        if forward_only:
            turns=min((state[2]-goal[2])%4,(goal[2]-state[2])%4)
            return rank(state)+turns*quarter_cost
        if not drive_turns or m.envelopes.segments[robot] is not None:
            return rank(state)
        dx,dy=goal[0]-state[0],goal[1]-state[1]
        turns=min((state[2]-goal[2])%4,(goal[2]-state[2])%4)
        if not turns and (dx if state[2]%2 else dy):
            turns=2
        # A shifted quarter turn advances at most this many cardinal cells.
        # Charge only the part of a necessary turn not already in Manhattan distance.
        span=max(1,int(m.envelopes.turn_axle(robot)/m.grid))
        return max(rank(state),abs(dx)+abs(dy)+turns*max(0,1+quarter_cost-span))

    first=(start,stage is not None,robot in getattr(m,"start_requires_translation",()))
    heappush(queue,(remaining_cost(start),0,0,0,first))
    parents={(0,first):None}
    route_cost={(0,first):(0,0)}
    # With no time-dependent constraints a later arrival at the same pose is dominated.
    # After the peer reaches its terminal hold and the last timed prohibition
    # expires, waiting at the same pose cannot open a new route.
    static_from=max(max((t+1 for t,_,_ in forbidden),default=0),len(reserved or ())-1)
    frontier={first:[(0,0)]} if static_from==0 else {}
    @lru_cache(maxsize=None)
    def traversable(a,b):
        return ((not hasattr(m,"packing_step") or m.packing_step(robot,a,b)) and
                m.clear_for(robot,m.xy(a),m.xy(b)))
    while queue:
        if getattr(m,"search_deadline",None) is not None:
            import time
            if time.monotonic()>m.search_deadline: raise SearchLimit("선택적 공동 접근 계산 예산")
        if getattr(m,"search_cancelled",None) and m.search_cancelled():
            from concurrent.futures import CancelledError
            raise CancelledError()
        _,effort,preference,neg_t,label_state=heappop(queue)
        s,departing,before_translation=label_state
        t=-neg_t
        if (effort,preference)!=route_cost[t,label_state] or t>=static_from and (t,t+effort) not in frontier[label_state]:
            continue
        final_step=(dock and s==entry and t+1<=horizon and t+1>=hold_after and
                    (t,entry[:2],goal[:2]) not in forbidden and compatible(t,entry,goal) and
                    m.clear_for(robot,m.xy(entry),m.xy(goal)))
        if final_step or (not dock and s==goal and t>=hold_after):
            path=[goal,s] if final_step else [s]
            while t:
                label_state=parents[t,label_state]
                path.append(label_state[0])
                t-=1
            return path[::-1]
        if t>=horizon:
            continue
        x,y,h=s
        dx,dy=DIR[h]
        choices=((x+dx,y+dy,h),(x,y,(h+1)%4),(x,y,(h-1)%4),s)
        if hasattr(m,"packing_step"):
            choices=tuple(m.envelopes.neighbors(robot,s))
        if robot in m.departures:
            xy=m.xy(s)
            x,y,rad=m.delivered_by[robot]
            if math.dist(xy,(x,y))<=radius+rad:
                choices=((s[0]+dx,s[1]+dy,h),(s[0]-dx,s[1]-dy,h),s)
        if dock and s==goal:
            choices=(*choices,entry)
        for q in choices:
            retreat=(robot==1 and getattr(getattr(m,"envelopes",None),"cell_grid",False)
                     and m.envelopes.is_initial_retreat(robot,s,q))
            if retreat and (not departing or s==stage): continue
            if departing and q!=s and not retreat and (s!=stage or s[:2]!=q[:2]): continue
            if before_translation and q[2]!=s[2]: continue
            successor=(q,departing and (q==s or retreat),before_translation and q==s)
            if (t,s[:2],q[:2]) in forbidden:
                continue
            yaw_steps=min((q[2]-s[2])%4,(s[2]-q[2])%4)
            cost=effort+yaw_steps*quarter_cost
            if (robot==0 and getattr(getattr(m,"envelopes",None),"husky_reverse",False)
                    and (q[0]-s[0])*dx+(q[1]-s[1])*dy<0):
                cost+=1
            if forward_only and yaw_steps:
                sign=1 if (q[2]-s[2])%4==1 else -1
                radius=(q[0]-s[0])*dx+(q[1]-s[1])*dy-round(m.envelopes.drive_axle(robot,sign)/m.grid)
                cost=effort+turn_cost(radius,quarter_cost)
            if robot==1 and getattr(m,"cardinal_cbs",False) and not forward_only and q[:2]!=s[:2] and q[2]==s[2]:
                # Reversing the whole crossing costs time at the lower reverse speed.
                # Short reverse docking and retreat edges remain available.
                if (q[0]-s[0])*dx+(q[1]-s[1])*dy<0:
                    cost+=1
            label=(t+1,t+1+cost)
            labels=frontier.get(successor,())
            if t+1>=static_from and any(k!=label and k[0]<=label[0] and k[1]<=label[1] for k in labels):
                continue
            est=t+1+rank(q)
            peer_time=min(t,len(reserved)-1) if reserved else 0
            if est>horizon or not traversable(s,q) or not compatible(peer_time,s,q):
                continue
            extra=m.envelopes.clearance_cost(robot,s,q) if hasattr(m,"envelopes") else 0
            if lane is not None and q[2]==s[2] and q[:2]!=s[:2]:
                ux,uy=DIR[s[2]]
                reverse=(q[0]-s[0])*ux+(q[1]-s[1])*uy<0
                extra=(horizon if reverse else 0)+(abs(q[1]-lane) if ux else 1)
            score=(cost,preference+extra)
            if score>=route_cost.get((t+1,successor),(math.inf,math.inf)): continue
            route_cost[t+1,successor]=score
            if t+1>=static_from:
                frontier[successor]=[k for k in labels if k[0]<label[0] or k[1]<label[1]]+[label]
            parents[t+1,successor]=label_state
            if len(parents)>m.cfg["max_astar_states"]:
                raise SearchLimit("A* 상태 한도")
            heappush(queue,(t+1+remaining_cost(q)+cost,cost,preference+extra,-t-1,successor))
    return None


def first_conflict(m, paths):
    for t in range(max(len(p) for p in paths)):
        full=[(p[min(t,len(p)-1)],p[min(t+1,len(p)-1)]) for p in paths]
        edges=[(a[:2],b[:2]) for a,b in full]
        conflict=(m.envelopes.grid_clash(full) if hasattr(m,"envelopes") else
                  separation(*[m.position(i,s) for i,e in enumerate(edges) for s in e])<=sum(m.radii))
        if conflict: return t,edges


def reserve_grid_paths(m,paths):
    """Try WAITs on the two CBS root paths with each complete body reserved."""
    end=tuple(len(path)-1 for path in paths)
    if not all(end): return None
    limit=m.cfg["horizon"]
    # Among schedules with the same number of slots, minimize the time active
    # bases spend stationary waiting for the other edge to finish.
    @lru_cache(maxsize=None)
    def duration(i,j,k):
        a,b=paths[i][j],paths[i][k]
        if a==b: return 0.
        key,nominal=m.envelopes.edge_model(i,m.grid_pose(a),m.grid_pose(b))
        rates=m.envelopes.edge_rates[i].get(key,())
        return nominal*max(1.,float(np.median(rates))) if rates else nominal

    queue=[(max(end),0.,0,0,(0,0))]
    best={(0,0):(0,0.)}
    parent={}
    while queue:
        if getattr(m,"search_cancelled",None) and m.search_cancelled(): raise CancelledError()
        if getattr(m,"search_deadline",None) is not None and time.monotonic()>m.search_deadline:
            raise SearchLimit("공동 시간 예약 탐색 예산")
        _,idle,_,t,at=heappop(queue)
        if (t,idle)!=best[at]: continue
        if at==end:
            order=[at]
            while at in parent:
                at=parent[at]
                order.append(at)
            return [[path[state[i]] for state in reversed(order)] for i,path in enumerate(paths)]
        for dh,dj in ((1,1),(1,0),(0,1)):
            nxt=(at[0]+dh,at[1]+dj)
            if any(k>b for k,b in zip(nxt,end)): continue
            bound=t+1+max(b-k for b,k in zip(end,nxt))
            if bound>limit: continue
            times=[duration(i,at[i],nxt[i]) for i in range(2)]
            seconds=max(times)
            waiting=idle+sum(seconds-times[i] for i in range(2) if at[i]<end[i])
            label=(t+1,waiting)
            if label>=best.get(nxt,(limit+1,math.inf)): continue
            if m.envelopes.grid_clash([(path[j],path[k]) for path,j,k in zip(paths,at,nxt)]): continue
            parent[nxt]=at
            best[nxt]=label
            heappush(queue,(bound,waiting,-sum(nxt),t+1,nxt))
    return None


def cbs(m,starts,validated_seed=None):
    for pair in (starts,m.goals):
        conflict=(m.envelopes.grid_clash([(s,s) for s in pair]) if hasattr(m,"envelopes") else
                  math.dist(m.position(0,pair[0]),m.position(1,pair[1]))<=sum(m.radii))
        if conflict: return None,0
    seq=count()
    queue=[]
    constraints=(frozenset(),frozenset())
    def root_path(i,s):
        seed=validated_seed[i] if validated_seed else None
        if seed is not None and getattr(getattr(m,"envelopes",None),"cell_grid",False):
            if (not seed or seed[0]!=s or seed[-1]!=m.goals[i] or
                    (i in m.holds and any(q!=s for q in seed)) or
                    (i in getattr(m,"start_requires_translation",()) and
                     next((q for q in seed if q!=s),s)[2]!=s[2]) or
                    not m.envelopes.valid_egress_path(i,seed) or
                    any(not m.packing_step(i,a,b) for a,b in zip(seed,seed[1:]))):
                seed=None
        recovery=getattr(m,"dock_reentries",{}).get(i)
        if recovery and s==m.goals[i]==recovery[0] and seed and all(q==s for q in seed):
            seed=None
        return seed if seed is not None else low_level(m,i,s,constraints[i])
    paths=[root_path(i,s) for i,s in enumerate(starts)]
    if None in paths:
        return None,0
    heappush(queue,(sum(map(len,paths)),next(seq),paths,constraints))
    incumbent=None
    seen={constraints}
    nodes=0
    while queue:
        if getattr(m,"search_deadline",None) is not None:
            import time
            if time.monotonic()>m.search_deadline: raise SearchLimit("선택적 공동 접근 계산 예산")
        lower,_,paths,cs=heappop(queue)
        nodes+=1
        if nodes>m.cfg["max_cbs_nodes"]:
            if incumbent is not None and m.case.get("packing"):
                return incumbent,nodes-1
            raise SearchLimit("CBS 분기 한도")
        conflict=first_conflict(m,paths)
        if not conflict:
            return paths,nodes
        if nodes==1:
            if m.case.get("packing"):
                timed=reserve_grid_paths(m,paths)
                if timed is not None and first_conflict(m,timed) is None:
                    return timed,nodes
            # Two feasible upper bounds accelerate long head-on conflicts. Only release
            # a bound after comparing it with the admissible CBS open-list minimum.
            for i in range(2):
                if i in m.holds: continue
                try:
                    detour=low_level(m,i,starts[i],cs[i],reserved=paths[1-i])
                except SearchLimit:
                    continue
                if detour:
                    candidate=paths.copy()
                    candidate[i]=detour
                    if not first_conflict(m,candidate) and (incumbent is None or sum(map(len,candidate))<sum(map(len,incumbent))):
                        incumbent=candidate
                        if m.case.get("packing") and getattr(m,"search_deadline",None):
                            # The live executor needs a certified timetable within its budget.
                            # Searching the opposite priority can otherwise discard this solution on timeout.
                            return incumbent,nodes
            # At a shared dock a shortest route can initially sweep through the waiting
            # peer. Find a feasible bound with that peer stationary, then allow it to
            # leave as soon as its timed path clears the first robot's swept footprint.
            if incumbent is None and m.case.get("packing") and not m.holds:
                for i in range(2):
                    peer=1-i
                    try:
                        first=low_level(m,i,starts[i],cs[i],reserved=[starts[peer]])
                        if not first: continue
                        # A straight shuttle can wait at its dock while a carton leaves the aisle.
                        # Choose its earliest collision-free departure before trying a moving detour.
                        if m.envelopes.lanes[peer] is not None:
                            direct=paths[peer]
                            for delay in range(min(len(first),m.cfg["horizon"]+2-len(direct))):
                                shuttle=[starts[peer]]*delay+direct
                                candidate=[first,shuttle] if i==0 else [shuttle,first]
                                if not first_conflict(m,candidate):
                                    incumbent=candidate
                                    break
                            if incumbent: break
                        second=low_level(m,peer,starts[peer],cs[peer],reserved=first)
                    except SearchLimit:
                        continue
                    if second:
                        candidate=[first,second] if i==0 else [second,first]
                        if not first_conflict(m,candidate):
                            incumbent=candidate
                            break
        if incumbent and (m.case.get("packing") and getattr(m,"search_deadline",None) or
                          nodes>=16 and (m.case.get("packing") or sum(len(p)-1 for p in incumbent)<=1.25*(lower-2))):
            return incumbent,nodes
        t,edges=conflict
        for i,edge in enumerate(edges):
            if i in m.holds: continue
            child=list(cs)
            child[i]=cs[i]|{(t,*edge)}
            key=tuple(child)
            if key in seen:
                continue
            seen.add(key)
            try:
                route=low_level(m,i,starts[i],child[i])
            except SearchLimit:
                if incumbent is not None and m.case.get("packing"):
                    return incumbent,nodes
                raise
            if route:
                routes=paths.copy()
                routes[i]=route
                heappush(queue,(sum(map(len,routes)),next(seq),routes,key))
    return None,nodes
