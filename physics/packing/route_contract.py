"""Ordered passages for the packing CBS lattice in the release map frame."""
from functools import lru_cache
import hashlib
import math
from pathlib import Path

import numpy as np
import yaml

from forward_drive import samples


def record_route_geometry(revision, envelopes,dispatch_slot=0):
    if getattr(envelopes, "cell_grid", False):
        # Validate the final grants, including retained paths and interrupted moves.
        # A stopped peer can own its measured, off-centre pose indefinitely.
        grid_paths = []
        drive_actions = []
        for robot, path in enumerate(revision["paths"]):
            actions = []
            for slot, (a, b) in enumerate(zip(path, path[1:])):
                segment = envelopes.forward_segment(robot, a, b)
                if segment is None:
                    raise ValueError(f"격자 예약 오류 robot={robot} slot={slot} {a} → {b}")
                turn, distance = segment[:2]
                action = "wait"
                if turn:
                    action = "turn_left" if turn > 0 else "turn_right"
                elif distance:
                    action = "forward" if distance > 0 else "reverse"
                actions.append(action)
            drive_actions.append(actions)
            grid_paths.append([envelopes.m.snap(x, y, math.degrees(h)) for x, y, h in path])
        revision["base_actions"] = drive_actions
        revision["arm_actions"] = [
            [("arm_forward" if (action=="forward")==(envelopes.arm_drive_sign[i]>0) else "arm_reverse")
             if action in ("forward","reverse") else action for action in actions]
            for i,actions in enumerate(drive_actions)]
        jackal=grid_paths[1]
        start=min(dispatch_slot,len(jackal)-1)
        if not envelopes.valid_egress_path(1,jackal[start:]):
            raise ValueError("초기 table3 출발 범위를 벗어난 Jackal 예약")
        retreat_slots=[j for j in range(start,len(jackal)-1)
                       if envelopes.is_initial_retreat(1,jackal[j],jackal[j+1])]
        revision["table3_departure"]=dict(robot="jackal_piper",origin=envelopes.initial_egress_origin,
            cursor=envelopes.initial_egress_cell,dispatch_slot=dispatch_slot,retreat_slots=retreat_slots,
            rejected_pivot_cells=sorted(getattr(envelopes,"initial_egress_rejected",())))
        revision.update(motion_model="cardinal_arm_leading", grid_paths=grid_paths, dock_connectors=[])
        from peer_geometry import handoff_berth
        berth=handoff_berth(envelopes)
        if berth is not None:
            path=revision["paths"][0]
            for slot,(start,end) in enumerate(zip(path,path[1:])):
                if tuple(end)!=berth[0] or start==end: continue
                seg=envelopes.forward_segment(0,start,end)
                if seg is None: continue
                pad=envelopes.authorized_padding(0,seg,tuple(start),tuple(end),envelopes.cargo[0])
                revision.setdefault("handoff_tracking",[]).append(dict(
                    robot=0,slot=slot,map_ends=[start,end],tracking_m=pad,parked_peer_pose=berth[1]))


def route_geometry(path, revision, robot, slot=0):
    """Expand only reserved docking edges, leaving all other CBS vertices intact."""
    if not path:
        return []
    first = min(slot, len(path) - 1)
    if revision.get("motion_model") == "cardinal_arm_leading":
        return path[first:]
    route = [path[first]]
    connectors = {entry["slot"]: entry for entry in revision.get("dock_connectors", ())
                  if entry["robot"] == robot}
    for index in range(first, len(path) - 1):
        start, end = path[index:index + 2]
        entry = connectors.get(index)
        if entry and tuple(map(tuple, entry["map_ends"])) == (tuple(start), tuple(end)):
            route.extend(entry["samples"][1:-1])
        route.append(end)
    return route


def touched(a, b):
    """All centre cells touched by a chord, including both neighbours at a corner."""
    dx,dy=b[0]-a[0],b[1]-a[1]
    start=tuple(math.floor(v+.5) for v in a)
    end=tuple(math.floor(v+.5) for v in b)
    x,y=start
    yield x,y
    sx,sy=(1 if dx>0 else -1),(1 if dy>0 else -1)
    tx=(x+sx*.5-a[0])/dx if dx else math.inf
    ty=(y+sy*.5-a[1])/dy if dy else math.inf
    while (x,y)!=end:
        if x!=end[0] and y!=end[1] and abs(tx-ty)<1e-10:
            yield x+sx,y
            yield x,y+sy
            x+=sx; y+=sy
            tx+=1/abs(dx); ty+=1/abs(dy)
        elif y==end[1] or x!=end[0] and tx<ty:
            x+=sx; tx+=1/abs(dx)
        else:
            y+=sy; ty+=1/abs(dy)
        yield x,y


@lru_cache(maxsize=1024)
def relative_trace(heading, dx, dy, end_heading, grid, axle, segment):
    a=(0.,0.,heading*math.pi/2)
    b=(dx*grid,dy*grid,end_heading*math.pi/2)
    xy=[(x/grid,y/grid) for x,y,_ in samples(a,b,axle,segment)]
    covered=set()
    # Directions and row at each crossed half-integer column are invariant under translation.
    crossings=[]
    for first,last in zip(xy,xy[1:]):
        covered.update(touched(first,last))
        left,right=sorted((first[0],last[0]))
        for column in range(math.ceil(left-.5),math.floor(right-.5)+1):
            cut=column+.5
            if (first[0]<cut)==(last[0]<cut): continue
            u=(cut-first[0])/(last[0]-first[0])
            crossings.append((column,first[1]+u*(last[1]-first[1]),1 if last[0]>first[0] else -1))
    return tuple(covered),tuple(crossings)


class Passage:
    def __init__(self, spec, grid, origin):
        self.grid=grid
        self.origin=tuple(origin)
        self.cells=frozenset((x,y) for y,low,high in spec["allowed_row_spans"] for x in range(low,high+1))
        self.cuts=tuple(tuple(cut) for cut in spec["ordered_x_cuts"])
        self.cut_by_column={c:(lo,hi) for c,lo,hi in self.cuts}
        self.direction=spec["direction"]
        self.witness=tuple(tuple(state) for state in spec["forward_cells"])
        self.start=tuple(spec["start_cell"])
        self.goal=tuple(spec["goal_cell"])
        if self.start not in self.cells or self.goal not in self.cells:
            raise ValueError("기준 경로 도크 누락")
        order=[self.start[0],*(c+.5 for c,_,_ in self.cuts),self.goal[0]]
        if not all((b-a)*self.direction>0 for a,b in zip(order,order[1:])):
            raise ValueError("필수 통과 순서 불일치")

    @lru_cache(maxsize=24)
    def cost_to_goal(self,goal,axle_cells,radii,quarter_cost):
        """Admissible A* bound on the directed passage lattice, without peer or obstacle pruning."""
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import dijkstra
        from forward_drive import neighbors
        index={p:k for k,p in enumerate(sorted(self.cells))}
        vertex=index.get(goal[:2])
        if vertex is None: return {}
        sources=[]; targets=[]; costs=[]
        for (x,y),k in index.items():
            for h in range(4):
                for dx,dy,nh in neighbors((0,0,h),axle_cells,radii):
                    dest=index.get((x+dx,y+dy))
                    if dest is None or dest==k and nh==h: continue
                    sources.append(dest*4+nh)
                    targets.append(k*4+h)
                    costs.append(1+quarter_cost*(nh!=h))
        size=len(index)*4
        graph=coo_matrix((costs,(sources,targets)),shape=(size,size)).tocsr()
        distance=dijkstra(graph,indices=vertex*4+goal[2],directed=True)
        return {(x,y,h):distance[4*k+h] for (x,y),k in index.items() for h in range(4)}

    def in_grid(self, pose):
        return tuple((pose[k]-self.origin[k])/self.grid for k in (0,1))

    def permits_cells(self, path):
        for x,y in path:
            if (x,y) not in self.cells: return False
        return True

    def ordered(self, a, b):
        if a[0]==b[0]: return True
        for col,low,high in self.cuts:
            cut=col+.5
            if (a[0]<cut)==(b[0]<cut): continue
            y=a[1]+(b[1]-a[1])*(cut-a[0])/(b[0]-a[0])
            if (b[0]-a[0])*self.direction<=0 or not low-.5<=y<=high+.5: return False
        return True

    def trace(self, poses):
        last=self.in_grid(poses[0])
        for pose in poses[1:]:
            p=self.in_grid(pose)
            if not self.ordered(last,p) or not self.permits_cells(touched(last,p)): return False
            last=p
        return True

    @lru_cache(maxsize=30000)
    def permits(self,a,b,axle,segment):
        if segment is None: return False
        if tuple(round(v) for v in self.in_grid(b)) not in self.cells: return False
        ag=self.in_grid(a)
        bg=self.in_grid(b)
        x,y=round(ag[0]),round(ag[1])
        dx,dy=round(bg[0])-x,round(bg[1])-y
        ha,hb=round(a[2]/(math.pi/2)),round(b[2]/(math.pi/2))
        if (max(abs(ag[0]-x),abs(ag[1]-y),abs(bg[0]-x-dx),abs(bg[1]-y-dy),
                abs(a[2]-ha*math.pi/2),abs(b[2]-hb*math.pi/2))<1e-8):
            shape=(round(segment[0],12),round(segment[1],12))
            offsets,crossings=relative_trace(ha%4,dx,dy,hb%4,self.grid,axle,shape)
            for column,row,sign in crossings:
                limits=self.cut_by_column.get(column+x)
                if limits and (sign!=self.direction or not limits[0]-.5<=y+row<=limits[1]+.5):
                    return False
            return all((x+i,y+j) in self.cells for i,j in offsets)
        if segment[0]==0:
            return self.trace((a,b))
        return self.trace(samples(a,b,axle,segment))


class Contracts:
    def __init__(self,m,filename):
        # In live runs the contract is pinned before both the preparer and the GUI import it.
        file=m.run/"control_source/packing"/filename
        if not file.is_file(): file=Path(__file__).with_name(filename)
        raw=file.read_bytes()
        self.digest=hashlib.sha256(raw).hexdigest()
        doc=yaml.safe_load(raw)
        if (doc["map_sha256"]!=m.release["files"]["maps/navigation.png"] or
                abs(doc["grid"]["cell_m"]-m.grid)>1e-10 or
                not np.allclose(doc["grid"]["origin"],m.grid_origin,rtol=0,atol=1e-9)):
            raise ValueError("기준 경로와 현재 지도 또는 CBS 격자 불일치")
        self.routes={key:Passage(spec,m.grid,m.grid_origin) for key,spec in doc["legs"].items()}
