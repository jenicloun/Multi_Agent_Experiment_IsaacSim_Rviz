"""The packing mission adapters for the original mapf.planner space-time A* and CBS."""
import numpy as np
from scipy.ndimage import distance_transform_edt

from planner import DIR,cbs,first_conflict,low_level,reserve_grid_paths


class PackingGraph:
    """The same planner interface as the reference packing mission."""
    def __init__(self,goals,config):
        self.goals=goals
        self.cfg=config
        self.holds={}
        self.case={"packing":True}
        self.radii=(0.,0.)
        self.approach=self.departures=()
        self.envelopes=self
        self.lanes=self.segments=(None,None)
        self.edge_rates=({}, {})

    def clearance_cost(self,i,a,b):
        return 0

    def grid_pose(self,a):
        return a

    def xy(self,a):
        return a[:2]


class CorridorGraph(PackingGraph):
    def __init__(self,m,i,goal):
        self.quarter_turn_cost=round(np.pi*.5*m.geometry[i]["linear_limit_m_s"]/(m.turn_speed(i)*m.grid))
        self.blocked=m.occupied_cells
        self.reference=getattr(m,"reference_distance",{}).get(i)
        rows,cols=self.blocked.shape
        super().__init__([goal,goal],dict(m.cfg,horizon=rows+cols))

    def neighbors(self,i,s):
        x,y,h=s
        if s[:2]==self.goals[i][:2] and s!=self.goals[i]:
            yield self.goals[i]
        for heading,(dx,dy) in enumerate(DIR):
            yield x+dx,y+dy,heading
        yield s

    def clear_for(self,i,a,b):
        x,y=b
        return 0<=y<self.blocked.shape[0] and 0<=x<self.blocked.shape[1] and not self.blocked[y,x]

    def packing_step(self,i,a,b):
        return self.clear_for(i,a[:2],b[:2])

    def clearance_cost(self,i,a,b):
        return min(10,round(self.reference[b[1],b[0]])) if self.reference is not None else 0


def corridor(m,i,start,goal):
    shift=2 if i and m.envelopes.arm_drive_sign[i]<0 else 0
    a=(*start[:2],(start[2]+shift)%4)
    b=(*goal[:2],(goal[2]+shift)%4)
    path=low_level(CorridorGraph(m,i,b),i,a,frozenset())
    if not path: return None
    mask=np.ones_like(m.occupied_cells,dtype=bool)
    for x,y,_ in path: mask[y,x]=False
    return path,distance_transform_edt(mask)*m.grid


class SweepGraph(PackingGraph):
    def __init__(self,m,routes,lookup):
        self.lookup=lookup
        from swept_timing import travel_seconds
        self.seconds=[[travel_seconds(m,i,b) for b in route] for i,route in enumerate(routes)]
        ends=[(len(r),0,0) for r in routes]
        super().__init__(ends,dict(m.cfg,horizon=sum(q[0] for q in ends)+1))

    def neighbors(self,i,s):
        if s!=self.goals[i]: yield s[0]+1,0,0
        yield s

    def packing_step(self,i,a,b):
        return a==b or b[0]==a[0]+1

    def clear_for(self,i,a,b):
        return True  # Each underlying transition owns a collision-checked full sweep.

    def grid_clash(self,edges):
        origin=tuple(a[0] for a,b in edges)
        advance=tuple(b[0]-a[0] for a,b in edges)
        return bool(self.lookup[advance][origin])

    def edge_model(self,i,a,b):
        return "sweep",self.seconds[i][a[0]]


def joint_schedule(m,routes,lookup):
    problem=SweepGraph(m,routes,lookup)
    # There is exactly one moving successor at each index on a fixed sweep.
    # The reference time-reservation search exhausts all wait/advance orderings.
    root=[[(k,0,0) for k in range(len(route)+1)] for route in routes]
    seed=reserve_grid_paths(problem,root) if first_conflict(problem,root) else root
    if seed is None:
        raise ValueError("두 고정 궤적의 전진·대기 조합 소진 · 공간 경로 재탐색 필요")
    paths,nodes=cbs(problem,[(0,0,0),(0,0,0)],validated_seed=seed)
    if paths is None:
        raise ValueError("CBS가 두 실행 궤적 사이의 안전한 이동·대기 예약을 찾지 못했습니다")
    return [[q[0] for q in path] for path in paths],nodes
