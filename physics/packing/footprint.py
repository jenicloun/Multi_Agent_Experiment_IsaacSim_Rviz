"""Oriented swept-footprint checks against the release pixels and surveyed furniture."""
from functools import lru_cache
import math
import os
import numpy as np
from dock_curve import curved,sample
from planner import point_segment

PEER_PADDING_M=.07
# Reserved axle tracking error in each body axis, in addition to obstacle clearance.
# Loaded skid steer exceeded 60 mm of axle displacement on the measured half-turn.
# A one-cell envelope must fit both the obstacle map and the peer reservation.
PIVOT_TRACK_M=.084
OFFSET_TRACK_M=PIVOT_TRACK_M

class Footprints:
    def __init__(self,m):
        self.m=m
        # Only the packing release with identity world/map axes reaches this point.
        grid=m.map.grid
        rows,cols=np.nonzero(m.map.occupied!=0)
        # The KD tree and pixel SAT tests share the raster's own metric axes.
        self.pixels=(np.column_stack((cols,grid.image_row(rows)))+.5)*grid.resolution
        from scipy.spatial import cKDTree
        self.occupied_tree=cKDTree(self.pixels)
        self.low=[]
        self.rest_vertices=[]
        self.full_vertices=[]
        self.loaded_hulls={}
        self.transit_hulls={}
        from assets import CFG
        from table_collision import Tables
        self.tables=Tables() if CFG.get("forward_drive",{}).get("cell_grid") else None
        self.table_sections={}
        # Per-run completion times. Keys describe motion and load, never docks
        # or object IDs. The planner works on a snapshot of these observations.
        self.edge_rates=[{},{}]
        # Transform each manufacturer's collision bounds in the actual transport posture.
        from xml.etree import ElementTree as ET
        from scipy.spatial.transform import Rotation
        from kinematics import matrix
        from planner import NAMES
        for i,name in enumerate(NAMES):
            desc=ET.parse(m.model_dir/name/"description.urdf")
            pos=m.models[i]["rest"]
            tf={desc.getroot().find("link").get("name"):np.eye(4),"base_link":np.eye(4)}
            by_child={j.find("child").get("link"):j for j in desc.findall("joint")}
            def pose(link):
                if link not in tf:
                    if link not in by_child: return np.eye(4)
                    j=by_child[link]
                    o=j.find("origin")
                    xyz=np.fromstring(o.get("xyz","0 0 0"),sep=" ") if o is not None else np.zeros(3)
                    rpy=np.fromstring(o.get("rpy","0 0 0"),sep=" ") if o is not None else np.zeros(3)
                    local=matrix(xyz,Rotation.from_euler("xyz",rpy))
                    axis=j.find("axis")
                    if axis is not None:
                        delta=np.fromstring(axis.get("xyz"),sep=" ")*pos.get(j.get("name"),0.)
                        local=local@(matrix(delta) if j.get("type")=="prismatic" else matrix(rot=Rotation.from_rotvec(delta)))
                    tf[link]=pose(j.find("parent").get("link"))@local
                return tf[link]
            points=[]
            all_points=[]
            shapes=[]
            for link,lboxes in m.models[i]["self_boxes"].items():
                for center,half in lboxes:
                    v=np.array([[*(np.array(center)+np.array(half)*[a,b,c]),1.] for a in (-1,1) for b in (-1,1) for c in (-1,1)])
                    vertices=(pose(link)@v.T).T
                    shape=vertices[:,:3].copy()
                    shape[:,2]-=m.models[i]["bounds"][0][2]
                    shapes.append(shape)
                    all_points.extend(vertices[:,:2])
                    if vertices[:,2].min()-m.models[i]["bounds"][0][2] <= CFG["table_size"][2]+.035:
                        points.extend(vertices[:,:2])
            self.low.append((np.min(points,axis=0),np.max(points,axis=0)))
            if self.tables:
                self.table_sections[i,None]=self.tables.sections(shapes)
            self.rest_vertices.append(np.asarray(points))
            self.full_vertices.append(np.asarray(all_points))
        for i,vertices in enumerate(self.full_vertices):
            self.register_transit_geometry(i,None,vertices)
        self.cargo=[None,None]
        self.terminal_shapes={}
        self.workspace=[None,None]
        self.station_work=None
        self.parked_regions={}
        self.lanes=[None,None]
        self.segments=[None,None]
        self.pivots=[m.cfg["turn_pivot_m"][name] for name in NAMES]
        if CFG.get("exact_archive"):
            self.pivots=list(CFG["forward_drive"].get("travel_axle_m",self.pivots))
        self.default_travel_axles=tuple(self.pivots)
        self.carton_loads=(False,False)
        self.rotation_pivots=[max(self.pivots[0],CFG.get("husky_shuttle_pivot_m",self.pivots[0])),self.pivots[1]]
        self.gates=[{},{}]
        self.passage=CFG.get("jackal_table2_passage")
        if self.passage:
            from assets import table_span
            table=self.passage["table"]
            x,y=CFG["tables"][table]
            w,d=table_span(table)
            self.table_edges=(x-w/2,x+w/2,y+d/2)
        self.forward=CFG.get("forward_drive")
        self.rejected_edges=frozenset()
        self.recovery_entries={}
        self.cell_grid=bool(self.forward and self.forward.get("cell_grid"))
        if self.cell_grid:
            self.full_navigation = os.environ.get("PACKING_TRIAL") == "grid-route"
            self.husky_reverse = self.full_navigation or os.environ.get("PACKING_TRIAL") in ("grid-husky-drive","grid-husky-retreat")
            piper_axis=math.cos(math.radians(CFG["piper_work_yaw_deg"]))
            if abs(abs(piper_axis)-1.)>1e-6:
                raise ValueError("Piper 작업 전방이 차동구동 종축과 일치해야 합니다")
            self.arm_drive_sign=(1,1 if piper_axis>0 else -1)
            station=CFG["start_docks"]["jackal_piper"]
            self.initial_egress_origin=None
            if station=="table3":
                work=CFG["docks"][station]
                xy=CFG.get("start_xy_map_m",{}).get(station,work[:2])
                self.initial_egress_origin=m.snap(*xy,work[2]-CFG["piper_work_yaw_deg"])
            self.initial_egress_cell=None
            self.initial_egress_rejected=frozenset()
            # Grid poses refer to base_link. The swept hull rotates around that cell centre.
            self.forward_axles=[0.,0.]
            self.forward_radii=(0,)
        elif self.forward:
            self.forward_radii=tuple(self.forward["radii_cells"])
            self.forward_axles=[round(d/m.grid)*m.grid for d in (self.forward.get("husky_axle_m",self.turn_axle(0)),self.pivots[1])]
        self.shuttle_berths=[m.snap(*CFG["docks"][n]) for n in ("husky_table1","husky_table2")]
        self.dock_legs=[None,None]

    def set_travel_load(self,i,load,recorded_axle=None):
        from assets import CFG
        from planner import NAMES
        carton=isinstance(load,str) and load in CFG.get("cartons",{})
        self.carton_loads=tuple(carton if robot==i else value for robot,value in enumerate(self.carton_loads))
        axle=self.default_travel_axles[i]
        if recorded_axle is not None:
            axle=float(recorded_axle)
        elif CFG.get("exact_archive") and carton:
            axle=self.forward.get("carton_travel_axle_m",{}).get(NAMES[i],axle)
        # A future-load forecast and a live CBS worker own shallow copies.
        self.pivots=list(self.pivots)
        self.pivots[i]=axle

    @lru_cache(maxsize=4)
    def work_berths(self,i):
        return frozenset(self.m.snap(*pose) for name,pose in self.m.docks[i].items()
                         if name.startswith(("husky_table","husky_pickup_")) or name=="husky_final")

    @lru_cache(maxsize=65536)
    def centered_state(self,pose):
        cell=self.m.snap(*pose[:2],math.degrees(pose[2]))
        center=self.m.grid_pose(cell)
        if math.dist(pose[:2],center[:2])>1e-6 or abs(math.remainder(pose[2]-center[2],2*math.pi))>1e-6:
            return None
        return cell

    def retreat_depth(self,s):
        """Distance in cells along the initial retreat ray, or -1 outside it."""
        from planner import DIR
        origin=self.initial_egress_origin
        if origin is None or s[2]!=origin[2]: return -1
        dx,dy=DIR[s[2]]
        x,y=s[0]-origin[0],s[1]-origin[1]
        return -self.arm_drive_sign[1]*(x*dx+y*dy) if x*dy==y*dx else -1

    def is_initial_retreat(self,i,s,q):
        if i!=1 or s[2]!=q[2] or abs(s[0]-q[0])+abs(s[1]-q[1])!=1: return False
        depth=self.retreat_depth(s)
        return depth>=0 and self.retreat_depth(q)==depth+1

    def egress_transition(self,i,cursor,s,q):
        """Update initial-departure authority on one grid edge, independent of sweep clearance."""
        if i!=1: return True,None
        s,q=tuple(s),tuple(q)
        if cursor is not None and cursor!=s: return False,cursor
        if s==q: return True,cursor
        if self.is_initial_retreat(i,s,q):
            return (True,q) if cursor==s else (False,cursor)
        if cursor is not None and cursor==self.initial_egress_origin and self.full_navigation:
            return True,None
        if cursor is not None and (cursor==self.initial_egress_origin or s[:2]!=q[:2]):
            return False,cursor
        return True,None

    def valid_egress_path(self,i,path):
        cursor=self.initial_egress_cell if i==1 else None
        if cursor is not None and path and tuple(path[0])!=cursor: return False
        for s,q in zip(path,path[1:]):
            permitted,cursor=self.egress_transition(i,cursor,s,q)
            if not permitted: return False
        return True

    def egress_stages(self,start):
        """Nearest candidate turn first; the planner still checks the entire timed path."""
        from planner import DIR
        s=start
        dx,dy=DIR[s[2]]
        sign=-self.arm_drive_sign[1]
        while True:
            if s!=self.initial_egress_origin and (
                    s==self.m.goals[1] or any(self.step(1,s,(s[0],s[1],(s[2]+turn)%4)) for turn in (-1,1))):
                yield s
            q=(s[0]+sign*dx,s[1]+sign*dy,s[2])
            if not self.step(1,s,q): return
            s=q

    def edge_samples(self,i,a,b):
        from forward_drive import samples
        a,b=tuple(a),tuple(b)
        segment=self.forward_segment(i,a,b)
        if segment is None: raise ValueError(f"예약할 수 없는 격자 간선 {a} → {b}")
        return samples(a,b,self.drive_axle(i,segment[0]),segment)

    def drive_axle(self,i,turn):
        if not self.cell_grid and i==0 and turn>0:
            return round(self.forward.get("husky_left_axle_m",self.forward_axles[0])/self.m.grid)*self.m.grid
        return self.forward_axles[i]

    def forward_segment(self,i,a,b):
        a,b=tuple(a),tuple(b)
        if self.cell_grid:
            # A stationary measured peer can reserve its exact (off-centre) footprint.
            if a==b: return 0.,0.
            start,end=self.centered_state(a),self.centered_state(b)
            if start is None or end is None: return None
            if self.is_initial_retreat(i,start,end):
                return 0.,-self.arm_drive_sign[i]*self.m.grid
            if end not in self.neighbors(i,start): return None
            if start[:2]==end[:2]:
                return math.remainder((end[2]-start[2])*math.pi/2,2*math.pi),0.
            from planner import DIR
            dx,dy=DIR[start[2]]
            along=(end[0]-start[0])*dx+(end[1]-start[1])*dy
            return 0.,along*self.m.grid
        from forward_drive import primitive
        return primitive(a,b,self.drive_axle(i,math.remainder(b[2]-a[2],2*math.pi)),self.m.grid,self.forward_radii)

    @lru_cache(maxsize=16000)
    def forward_sections(self,i,a,b,cargo,margin):
        from forward_drive import samples
        from local_geometry import extent
        segment=self.forward_segment(i,a,b)
        if segment is None: return None
        poses=np.asarray(samples(a,b,self.drive_axle(i,segment[0]),segment))
        c,s=np.cos(poses[:,2]),np.sin(poses[:,2])
        rotations=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        hull=self.transit_hulls.get((i,cargo))
        if hull is None:
            lo,hi=extent(self.m.models[i],cargo)
            hull=np.asarray([(x,y) for x in (lo[0],hi[0]) for y in (lo[1],hi[1])])
        hull=np.asarray(hull)
        world=hull@rotations+poses[:,None,:2]
        # Every corner follows a circular arc. Its maximum distance from its
        # sampled chord is bounded by the sagitta.
        turn,radius=segment[:2]
        reach=np.linalg.norm(hull,axis=1).max()+abs(self.drive_axle(i,segment[0]))+abs(radius)
        pad=margin+reach*(1-math.cos(abs(turn)/(2*(len(poses)-1))))
        from forward_drive import DockShift,dock_sample_bound
        if isinstance(segment,DockShift):
            pad=margin+dock_sample_bound(a,b,np.linalg.norm(hull,axis=1).max(),len(poses)-1,segment.base_ahead_m)
        return [(v.min(axis=(0,1))-pad,v.max(axis=(0,1))+pad)
                for k in range(0,len(poses)-1,8) for v in (world[k:k+9],)]

    @lru_cache(maxsize=48000)
    def forward_padding(self,i,segment,a,b,cargo):
        from forward_drive import DockShift
        if isinstance(segment,DockShift): return self.forward["turn_tracking_m"][i]
        if segment[0]:return self.forward["turn_tracking_m"][i]
        normal=self.forward["line_tracking_m"]
        if self.cell_grid and i==0:
            start,end=(self.m.snap(*p[:2],math.degrees(p[2])) for p in (a,b))
            at_berth=start in self.work_berths(i) or end in self.work_berths(i)
            if at_berth and not self.straight_clear(i,a,segment[1],cargo,normal):
                # Keep the widest proven tracking corridor into the work berth. The
                # underlying swept test already includes the separate hard clearance.
                low,high=min(normal,self.m.grid/4),normal
                if not self.straight_clear(i,a,segment[1],cargo,low):
                    return low  # the subsequent sweep rejects this edge
                for _ in range(12):
                    trial=(low+high)/2
                    if self.straight_clear(i,a,segment[1],cargo,trial):
                        low=trial
                    else:
                        high=trial
                return low
        if not segment[1]:return normal
        wide=self.forward.get("open_line_tracking_m",normal)
        if wide>normal and self.straight_clear(i,a,segment[1],cargo,wide):
            if i==0 or not self.passage or self.passage_distance(i,a,b,cargo,wide)>=self.passage["minimum_gap_m"]+wide:
                return wide
        return normal

    def neighbors(self,i,state):
        if self.cell_grid:
            from planner import DIR
            x,y,h=state
            dx,dy=DIR[h]
            sign=self.arm_drive_sign[i]
            turns_and_wait=((x,y,(h-1)%4),(x,y,(h+1)%4),state)
            moves=((x+sign*dx,y+sign*dy,h),*turns_and_wait)
            if i==0 and self.husky_reverse:
                return (*moves,(x-dx,y-dy,h))
            cursor=self.initial_egress_cell
            if i==1 and cursor is not None and self.retreat_depth(state)>=self.retreat_depth(cursor):
                retreat=(x-sign*dx,y-sign*dy,h)
                if self.is_initial_retreat(i,state,retreat): return (*moves,retreat)
            return moves
        if self.forward:
            from forward_drive import neighbors
            return tuple(neighbors(state,round(self.forward_axles[i]/self.m.grid),
                                   self.forward_radii,round(self.drive_axle(i,1)/self.m.grid)))
        from planner import DIR
        x,y,h=state
        dx,dy=DIR[h]
        choices=((x+dx,y+dy,h),(x-dx,y-dy,h),(x,y,(h+1)%4),(x,y,(h-1)%4),state)
        if i==0 and getattr(self.m,"cardinal_cbs",False):
            turns=[(x,y,(h+2)%4)]
            if self.segments[i] is not None:
                # A shuttle turnaround is a rotation about one booked axle.
                # Joining two offset turns used to release that axle mid-turn.
                return (*choices,*turns)
            for end in ((h+1)%4,(h-1)%4):
                nx,ny=DIR[end]
                for cells in range(1,1+int(self.turn_axle(i)/self.m.grid)):
                    turns.extend(((x-cells*nx,y-cells*ny,end),(x+cells*dx,y+cells*dy,end)))
            return (*choices,*turns)
        return choices

    def register_low_geometry(self,i,cargo,vertices):
        # Preserve all measured parts below the tabletop plus the reference wheel/chassis shape.
        from scipy.spatial import ConvexHull
        points=np.vstack([self.rest_vertices[i],np.asarray(vertices).reshape(-1,2)])
        hull=points[ConvexHull(points).vertices]
        self.loaded_hulls[i,cargo]=hull
        return hull

    def register_transit_geometry(self,i,cargo,vertices,*,complete=False):
        """Use the full measured scene geometry when every body and payload was captured."""
        from scipy.spatial import ConvexHull
        points=np.asarray(vertices) if complete else np.vstack((self.full_vertices[i],vertices))
        self.transit_hulls[i,cargo]=tuple(map(tuple,points[ConvexHull(points).vertices]))

    @lru_cache(maxsize=16000)
    def straight_polygon(self,i,a,b,cargo,hull):
        # Rotations and sideways curves use the existing swept section test.
        from scipy.spatial import ConvexHull
        if abs(math.remainder(a[2]-b[2],2*math.pi))>1.e-8 or curved(a,b):
            return None
        c,s=math.cos(a[2]),math.sin(a[2])
        verts=np.asarray(hull)@np.array([[c,s],[-s,c]])
        points=[verts+a[:2],verts+b[:2]]
        if (b[0]-a[0])*c+(b[1]-a[1])*s>0:
            # Same controller setback allowance used by bounds().
            setback=.13*np.array([c,s])
            points.extend([points[0]-setback,points[1]-setback])
        points=np.concatenate(points)
        swept=ConvexHull(points)
        return points[swept.vertices],swept.equations[:,:2]

    @lru_cache(maxsize=120000)
    def valid(self,i,x,y,h,margin,cargo,refine_pixels=False,world_pad=0.):
        model=self.m.models[i]
        lo,hi=np.array(model["bounds"])[:,:2]
        if cargo:
            lo=np.minimum(lo,cargo[:2])
            hi=np.maximum(hi,cargo[2:4])
        half=(hi-lo)/2+margin
        axes=np.array([[math.cos(h),math.sin(h)],[-math.sin(h),math.cos(h)]])
        c=np.array((x,y))+(lo+hi)/2@axes
        wh=np.abs(axes).T@half
        # Separating axes of both the mobile rectangle and each world-aligned obstacle.
        block_lo,block_hi=self.low[i]
        if cargo and len(cargo)==8:
            block_lo=np.minimum(block_lo,cargo[4:6])
            block_hi=np.maximum(block_hi,cargo[6:8])
        block_half=(block_hi-block_lo)/2+margin
        block_c=np.array((x,y))+(block_lo+block_hi)/2@axes
        block_wh=np.abs(axes).T@block_half
        for wx,wy,w,d in self.m.walls:
            other=np.array([w,d])/2+world_pad
            wall=(wx,wy,w,d)
            bands=self.table_sections.get((i,cargo))
            if self.cell_grid and bands is not None and wall in self.tables.rectangles:
                if (np.all(np.abs(np.array([wx,wy])-c)<=wh+other) and
                    self.tables.overlaps(wall,bands,np.array([[x,y]]),axes[None],margin,world_pad)):
                    return False
                continue
            delta=np.array([wx,wy])-block_c
            if np.all(np.abs(delta)<=block_wh+other) and np.all(np.abs(axes@delta)<=block_half+np.abs(axes)@other):
                hull=self.loaded_hulls.get((i,cargo))
                if hull is None: return False
                # A broad rectangle can have an empty corner between a wheel and a forward link.
                # A separating world axis proves clearance for every collider, with the same padding.
                measured=hull@axes+np.array((x,y))
                pad=margin*np.abs(axes).sum(axis=0)
                center=np.array((wx,wy))
                if not (np.any(measured.max(axis=0)+pad<center-other) or
                        np.any(measured.min(axis=0)-pad>center+other)): return False
        grid=self.m.map.grid
        axes=axes@grid.axes.T
        position=grid.local((x,y))
        c=position+(lo+hi)/2@axes
        wh=np.abs(axes).T@half
        if np.any(c-wh-world_pad<0) or np.any(c+wh+world_pad>=np.array((grid.width,grid.height))*grid.resolution): return False
        cell=self.m.res/2+world_pad
        nearby=self.occupied_tree.query_ball_point(c,float(max(wh)+cell),p=np.inf)
        near=self.pixels[nearby]-c
        near=near[np.all(np.abs(near)<=wh+cell,axis=1)]
        hit=near[np.all(np.abs(near@axes.T)<=half+cell*np.abs(axes).sum(axis=1),axis=1)]
        if not len(hit): return True
        if not refine_pixels: return False
        # The broad rectangle combines the frontmost link with the widest wheel.
        # Test each occupied square against the hull of every rest collider and
        # the entire measured load envelope, padded in the same body axes.
        hull,normals,limits=self.padded_hull(i,cargo,margin)
        world=hull@axes
        relative=hit+c-position
        inside_world=np.all((relative>=world.min(axis=0)-cell)&(relative<=world.max(axis=0)+cell),axis=1)
        projected=relative[inside_world]@axes.T@normals.T
        support=cell*np.abs(normals@axes).sum(axis=1)
        return not np.any(np.all(projected<=limits+support+1.e-9,axis=1))

    @lru_cache(maxsize=128)
    def padded_hull(self,i,cargo,margin):
        from scipy.spatial import ConvexHull
        vertices=self.full_vertices[i]
        hull=self.transit_hulls.get((i,cargo))
        if hull is not None:
            vertices=np.asarray(hull)
        elif cargo:
            corners=[(x,y) for x in (cargo[0],cargo[2]) for y in (cargo[1],cargo[3])]
            vertices=np.vstack([vertices,corners])
        boundary=vertices[ConvexHull(vertices).vertices]
        padding=np.array([(a*margin,b*margin) for a in (-1,1) for b in (-1,1)])
        expanded=(boundary[:,None,:]+padding).reshape(-1,2)
        hull=ConvexHull(expanded)
        return expanded[hull.vertices],hull.equations[:,:2],-hull.equations[:,2]
    def turn_axle(self,i):
        # Bound the measured skid pivot under changing wheel loads. During
        # the first loaded turn the base swept 0.099 m at 0.497 rad.
        return min(self.rotation_pivots[i],max(self.pivots[i],.226))

    def arc_clear(self,i,anchor,angles,setback,margin,cargo,world_pad=0.):
        """Batch the same occupied-square and furniture tests used at each sweep sample."""
        from local_geometry import extent
        angles=np.asarray(angles)
        c,s=np.cos(angles),np.sin(angles)
        rotations=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        absolute=np.abs(rotations)
        positions=np.asarray(anchor)-np.asarray(setback)[...,None]*rotations[:,0,:]
        lo,hi=extent(self.m.models[i],cargo)
        half=(hi-lo)/2+margin
        low,high=self.low[i]
        if cargo and len(cargo)==8:
            low=np.minimum(low,cargo[4:6])
            high=np.maximum(high,cargo[6:8])
        furniture_half=(high-low)/2+margin
        furniture_center=positions+(low+high)/2@rotations
        hull=self.loaded_hulls.get((i,cargo))
        for x,y,w,d in self.m.walls:
            other=np.array([w,d])/2+world_pad
            center=np.array([x,y])
            wall=(x,y,w,d)
            bands=self.table_sections.get((i,cargo))
            if self.cell_grid and bands is not None and wall in self.tables.rectangles:
                near=np.all(np.abs(center-(positions+(lo+hi)/2@rotations))<=half@absolute+other,axis=1)
                if np.any(near) and self.tables.overlaps(wall,bands,positions[near],rotations[near],margin,world_pad):
                    return False
                continue
            delta=center-furniture_center
            hit=(np.all(np.abs(delta)<=furniture_half@absolute+other,axis=1) &
                 np.all(np.abs(np.einsum("ni,nji->nj",delta,rotations))<=
                        furniture_half+np.einsum("i,nji->nj",other,absolute),axis=1))
            if np.any(hit):
                if hull is None: return False
                vertices=hull@rotations[hit]+positions[hit,None,:]
                pad=margin*absolute[hit].sum(axis=1)
                overlap=(np.all(vertices.max(axis=1)+pad>=center-other,axis=1) &
                         np.all(vertices.min(axis=1)-pad<=center+other,axis=1))
                if np.any(overlap): return False

        grid=self.m.map.grid
        positions=grid.local(positions)
        rotations=rotations@grid.axes.T
        absolute=np.abs(rotations)
        centers=positions+(lo+hi)/2@rotations
        widths=half@absolute
        if np.any(centers-widths-world_pad<0) or np.any(centers+widths+world_pad>=np.array((grid.width,grid.height))*grid.resolution):
            return False
        cell=self.m.res/2+world_pad
        lower=(centers-widths-cell).min(axis=0)
        upper=(centers+widths+cell).max(axis=0)
        nearby=self.occupied_tree.query_ball_point((lower+upper)/2,float(max(upper-lower))/2+1e-9,p=np.inf)
        if not nearby: return True
        pixels=self.pixels[nearby]
        delta=pixels[None,:,:]-centers[:,None,:]
        yaw,point=np.nonzero(np.all(np.abs(delta)<=widths[:,None,:]+cell,axis=2))
        local=np.einsum("ki,kji->kj",delta[yaw,point],rotations[yaw])
        broad=np.all(np.abs(local)<=half+cell*absolute[yaw].sum(axis=2),axis=1)
        yaw,point=yaw[broad],point[broad]
        if not len(yaw): return True
        hull,normals,limits=self.padded_hull(i,cargo,margin)
        relative=pixels[point]-positions[yaw]
        world=hull@rotations
        hit=np.all(relative>=world.min(axis=1)[yaw]-cell,axis=1)&np.all(relative<=world.max(axis=1)[yaw]+cell,axis=1)
        yaw,relative=yaw[hit],relative[hit]
        if not len(yaw): return True
        support=cell*np.abs(normals@rotations).sum(axis=2)
        local=np.einsum("ki,kji->kj",relative,rotations[yaw])
        return not np.any(np.all(local@normals.T<=limits+support[yaw]+1e-9,axis=1))

    def turnaround(self,i,x,y,heading,cargo):
        return self.turn_spec(i,x,y,heading,cargo)[0]

    @lru_cache(maxsize=8192)
    def turn_spec(self,i,x,y,heading,cargo):
        """Choose a complete physical turn and its enforced axle tracking bound."""
        if i!=0: return 0,0.
        pivot=self.turn_axle(i)
        def clear(h,d):
            return self.valid(i,x-d*math.cos(h),y-d*math.sin(h),h,.060,cargo,
                              refine_pixels=True,world_pad=PIVOT_TRACK_M)
        if all(clear(h,d) for h in (heading,heading+math.pi) for d in np.linspace(0.,pivot,9)):
            for sign in (1,-1):
                if self.arc_clear(i,(x,y),np.linspace(heading,heading+sign*math.pi,401),pivot,.060,cargo,PIVOT_TRACK_M):
                    return sign,PIVOT_TRACK_M
        return 0,0.

    @lru_cache(maxsize=40000)
    def offset_pivot(self,i,a,b):
        """A quarter turn at a grid axle, with a cardinal entry or exit inside the axle sweep."""
        if i!=0 or not getattr(self.m,"cardinal_cbs",False): return None
        dx,dy=b[0]-a[0],b[1]-a[1]
        g=self.m.grid
        delta=math.remainder(b[2]-a[2],2*math.pi)
        cells=round((abs(dx)+abs(dy))/g)
        if not 1<=cells<=int(self.turn_axle(i)/g) or abs(abs(delta)-math.pi/2)>1e-6: return None
        g*=cells
        if math.hypot(dx+g*math.cos(b[2]),dy+g*math.sin(b[2]))<1e-6:
            return a[:2],0.,g,delta
        if math.hypot(dx-g*math.cos(a[2]),dy-g*math.sin(a[2]))<1e-6:
            return b[:2],g,0.,delta
        return None

    @lru_cache(maxsize=24000)
    def offset_clear(self,i,a,b,cargo):
        anchor,entry,exit_distance,delta=self.offset_pivot(i,a,b)
        r=self.turn_axle(i)
        def valid(h,d):
            return self.valid(i,anchor[0]-d*math.cos(h),anchor[1]-d*math.sin(h),h,.055+.005,cargo,True,OFFSET_TRACK_M)
        for angle,distance in ((a[2],entry),(b[2],exit_distance)):
            if not all(valid(angle,d) for d in np.linspace(distance,r,21)): return False
        return self.arc_clear(i,anchor,a[2]+delta*np.linspace(0.,1.,201),r,.060,cargo,OFFSET_TRACK_M)

    @lru_cache(maxsize=64000)
    def passage_gap(self,a,b,cargo,hull,tracking):
        """Lowest load/body point when its horizontal sweep crosses the table gate."""
        left,right,top=self.table_edges
        if self.forward and self.forward_segment(1,a,b) is not None:
            regions=self.forward_sections(1,a,b,cargo,0.)
            gate=self.passage["gate_extension_m"]+tracking
            return min((lo[1]-top for lo,hi in regions if hi[0]>=left-gate and lo[0]<=right+gate),default=math.inf)
        buffer=self.passage["gate_extension_m"]+tracking
        vertices=np.asarray(hull)
        angle=math.remainder(b[2]-a[2],2*math.pi)
        length=math.dist(a[:2],b[:2])
        pivot=self.rotation_pivots[1]
        curve=curved(a,b)
        count=max(1,math.ceil(length/.03),math.ceil(abs(angle)/.025))
        radius=float(np.linalg.norm(vertices,axis=1).max())
        forward=(b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])>0
        if not curve and (min(a[0],b[0])-radius-max(.13,abs(pivot))>right+buffer or
                          max(a[0],b[0])+radius+max(.13,abs(pivot))<left-buffer):
            return math.inf
        if not curve and abs(angle)<1e-8:
            c,s=math.cos(a[2]),math.sin(a[2])
            body=vertices@np.array([[c,s],[-s,c]])
            low=body.min(axis=0)+np.minimum(a[:2],b[:2])
            high=body.max(axis=0)+np.maximum(a[:2],b[:2])
            if forward:
                low+=np.minimum([0.,0.],[-.13*c,-.13*s])
                high+=np.maximum([0.,0.],[-.13*c,-.13*s])
            return low[1]-top if high[0]>=left-buffer and low[0]<=right+buffer else math.inf
        # Pad between yaw samples. Straight translations have exact endpoint extrema.
        pad=(radius+abs(pivot))*abs(angle)/count/2
        minimum=math.inf
        previous=None
        for j in range(count+1):
            t=j/count
            x,y,h=sample(a,b,t,self.pivots[1]) if curve else (
                a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*angle)
            c,s=math.cos(h),math.sin(h)
            world=vertices@np.array([[c,s],[-s,c]])+[x,y]
            # The follower centers the drive axle for pivots and can back up
            # to correct a forward straight. Reserve those real motions too.
            setback=pivot if abs(angle)>.03 else .13 if length and (b[0]-a[0])*c+(b[1]-a[1])*s>0 else 0.
            low=world.min(axis=0)+np.minimum([0.,0.],[-setback*c,-setback*s])-pad
            high=world.max(axis=0)+np.maximum([0.,0.],[-setback*c,-setback*s])+pad
            if previous is not None:
                lo=np.minimum(low,previous[0])
                hi=np.maximum(high,previous[1])
                if hi[0]>=left-buffer and lo[0]<=right+buffer: minimum=min(minimum,lo[1]-top)
            previous=low,high
        return minimum

    def passage_distance(self,i,a,b,cargo,tracking=0.):
        if i!=1 or not self.passage: return math.inf
        hull=self.transit_hulls.get((i,cargo))
        if hull is None:
            from local_geometry import extent,rectangle
            hull=tuple(rectangle(*extent(self.m.models[i],cargo)))
        return self.passage_gap(tuple(a),tuple(b),cargo,hull,tracking)

    def crosses_table_passage(self,start_x,goal_x):
        if not self.passage: return False
        left,right,_=self.table_edges
        return min(start_x,goal_x)<=right and max(start_x,goal_x)>=left

    def clearance_cost(self,i,s,q):
        if i!=1 or not self.passage or s==q: return 0
        a,b=[self.m.grid_pose(c) for c in (s,q)]
        gap=self.passage_distance(i,a,b,self.cargo[i])
        return max(0,math.ceil((self.passage["preferred_gap_m"]-gap)/self.m.grid)) if math.isfinite(gap) else 0

    @lru_cache(maxsize=512)
    def straight_polygons(self,i,cargo,heading,distance):
        from scipy.spatial import ConvexHull
        c,s=math.cos(heading),math.sin(heading)
        axes=np.array([[c,s],[-s,c]])
        delta=np.array([c,s])*distance
        full=self.padded_hull(i,cargo,.032)[0]
        low=self.loaded_hulls.get((i,cargo))
        if low is None:
            lo,hi=self.low[i]
            if cargo and len(cargo)==8:
                lo,hi=np.minimum(lo,cargo[4:6]),np.maximum(hi,cargo[6:8])
            low=np.array([(x,y) for x in (lo[0],hi[0]) for y in (lo[1],hi[1])])
        square=np.array([(x,y) for x in (-.032,.032) for y in (-.032,.032)])
        padded=(low[:,None,:]+square).reshape(-1,2)
        polygons=[]
        for points in (full,padded):
            points=points@axes
            swept=np.vstack((points,points+delta))
            hull=ConvexHull(swept)
            vertices=swept[hull.vertices]
            polygons.append((vertices.min(axis=0),vertices.max(axis=0),hull.equations))
        return polygons

    def straight_clear(self,i,pose,distance,cargo,pad):
        # Translation at constant yaw sweeps the exact convex extrusion. A
        # sampling-distance pad in every direction can close an outward edge
        # even when the stopped chassis and every point of the edge fit.
        center=np.asarray(pose[:2])
        full,low=self.straight_polygons(i,cargo,pose[2],round(distance,8))
        def overlaps(shape,locations,half):
            lower,upper,planes=shape
            near=locations-center
            hit=np.all(near+half>=lower,axis=1)&np.all(near-half<=upper,axis=1)
            if not np.any(hit):return False
            return bool(np.any(np.all(near[hit]@planes[:,:2].T+planes[:,2]
                                      <=half[hit]@np.abs(planes[:,:2]).T+1e-9,axis=1)))
        walls=np.asarray(self.m.walls)
        if len(walls) and overlaps(full,walls[:,:2],walls[:,2:]/2+pad):
            bands=self.table_sections.get((i,cargo))
            for wall in walls:
                if self.cell_grid and bands is not None and tuple(wall) in self.tables.rectangles:
                    if not overlaps(full,wall[None,:2],wall[None,2:]/2+pad):
                        continue
                    c,s=math.cos(pose[2]),math.sin(pose[2])
                    positions=np.array([center,center+np.array([c,s])*distance])
                    rotations=np.tile([[c,s],[-s,c]],(2,1,1))
                    if self.tables.overlaps(wall,bands,positions,rotations,.032,pad,translation=True):return False
                elif overlaps(low,wall[None,:2],wall[None,2:]/2+pad):return False
        grid=self.m.map.grid
        center=grid.local(center)
        if grid.origin[2]:
            full,_=self.straight_polygons(i,cargo,pose[2]-grid.origin[2],round(distance,8))
        lo,hi=full[0]+center-pad,full[1]+center+pad
        if np.any(lo<0) or np.any(hi>=grid.resolution*np.array((grid.width,grid.height))):return False
        halfcell=self.m.res/2
        ids=self.occupied_tree.query_ball_point((lo+hi)/2,max(hi-lo)/2+halfcell+1e-8,p=np.inf)
        return not ids or not overlaps(full,self.pixels[ids],np.full((len(ids),2),halfcell+pad))

    @lru_cache(maxsize=64000)
    def sweep(self,i,s,q,cargo):
        a,b=self.m.xy(s),self.m.xy(q)
        delta=math.remainder((q[2]-s[2])*math.pi/2,2*math.pi)
        pa,pb=(*a,self.m.angle(s[2])),(*b,self.m.angle(q[2]))
        if self.forward:
            from forward_drive import DockShift,dock_pose,dock_sample_bound,samples
            segment=self.forward_segment(i,pa,pb)
            if segment is None: return False
            poses=np.asarray(samples(pa,pb,self.drive_axle(i,segment[0]),segment))
            turn,radius=segment[:2]
            pad=self.forward_padding(i,segment,pa,pb,cargo)
            if i==1 and self.passage:
                if self.passage_distance(i,pa,pb,cargo,pad)<self.passage["minimum_gap_m"]+pad: return False
            if not turn and not isinstance(segment,DockShift):
                return self.straight_clear(i,pa,radius,cargo,pad)
            # Bound the travel of every body corner between adjacent samples.
            from local_geometry import extent
            lo,hi=extent(self.m.models[i],cargo)
            reach=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
            gap=((reach+abs(self.drive_axle(i,segment[0]))+radius)*abs(turn) if turn else radius)/(2*(len(poses)-1))
            if isinstance(segment,DockShift):
                gap=dock_sample_bound(pa,pb,reach,len(poses)-1,segment.base_ahead_m)
                if self.arc_clear(i,poses[:,:2],poses[:,2],0.,.032,cargo,pad+gap): return True
                if not self.arc_clear(i,poses[:,:2],poses[:,2],0.,.032,cargo,pad): return False
                # Subdivide intervals near furniture. A fast outward translation near a dock
                # need not consume the whole sample travel distance as a permanent margin.
                def interval(t0,t1,bound):
                    midpoint=(t0+t1)/2
                    x,y,yaw=dock_pose(pa,pb,midpoint,segment.base_ahead_m)
                    if self.arc_clear(i,(x,y),[yaw],0.,.032,cargo,pad+bound): return True
                    if bound < 1e-5 or not self.arc_clear(i,(x,y),[yaw],0.,.032,cargo,pad):
                        return False
                    return interval(t0,midpoint,bound/2) and interval(midpoint,t1,bound/2)
                knots=np.linspace(0.,1.,len(poses))
                return all(interval(t0,t1,gap) for t0,t1 in zip(knots,knots[1:]))
            return self.arc_clear(i,poses[:,:2],poses[:,2],0.,.032,cargo,pad+gap)
        if i==1 and self.passage and self.passage_distance(i,pa,pb,cargo,self.passage["planning_tracking_m"])<self.passage["minimum_gap_m"]+self.passage["planning_tracking_m"]:
            return False
        if s[2]!=q[2]:
            if s[:2]!=q[:2]:
                return bool(self.offset_pivot(i,pa,pb)) and self.offset_clear(i,pa,pb,cargo)
            if abs(delta)>math.pi/2+1e-8:
                return bool(self.turnaround(i,*a,pa[2],cargo))
            # The follower centres the physical axle at this grid vertex,
            # turns, and settles base_link at the same vertex. Include every
            # offset between base_link and the calibrated axle throughout.
            pivot=self.rotation_pivots[i]
            angles=np.repeat(np.linspace(pa[2],pa[2]+delta,33),3)
            return self.arc_clear(i,a,angles,np.tile((0.,pivot/2,pivot),33),.055,cargo)
        if (s[0]!=q[0] if s[2]%2 else s[1]!=q[1]): return False
        return all(self.valid(i,a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),pa[2],.032,cargo,
                              refine_pixels=True) for u in np.linspace(0.,1.,7))
    @lru_cache(maxsize=30000)
    def bounds(self,i,a,b,cargo):
        lo,hi=np.array(self.m.models[i]["bounds"])[:,:2]
        if cargo: lo=np.minimum(lo,cargo[:2]); hi=np.maximum(hi,cargo[2:4])
        corners=np.array([[x,y] for x in (lo[0],hi[0]) for y in (lo[1],hi[1])])
        delta=math.remainder(b[2]-a[2],2*math.pi)
        samples=[]
        half_turn=abs(abs(delta)-math.pi)<1e-6 and a[:2]==b[:2]
        offset=self.offset_pivot(i,a,b)
        if offset:
            anchor,entry,exit_distance,delta=offset
        if half_turn:
            sign=self.turnaround(i,*a[:2],a[2],cargo)
            if sign: delta=sign*math.pi
        pivot=self.rotation_pivots[i]
        bend=curved(a,b)
        for t in np.linspace(0,1,97 if half_turn or offset else 33 if bend else 9 if abs(delta)>.03 else 2):
            x,y,ang=sample(a,b,t,self.pivots[i]) if bend else (a[0]*(1-t)+b[0]*t,a[1]*(1-t)+b[1]*t,a[2]+t*delta)
            if offset: x,y=anchor
            c,s=math.cos(ang),math.sin(ang)
            pos=np.array([x,y])
            v=corners@np.array([[c,s],[-s,c]])+pos
            samples.append(v)
            if not bend and abs(delta)>.03: samples.append(v-np.array([c,s])*pivot)
            elif not bend and a[:2]!=b[:2]:
                direction=math.copysign(1.,(b[0]-a[0])*c+(b[1]-a[1])*s)
                if direction>0: samples.append(v-.13*np.array([c,s]))
        pts=np.vstack(samples)
        padding=PEER_PADDING_M+(math.sqrt(2)*PIVOT_TRACK_M if half_turn or offset else 0.)
        return pts.min(axis=0)-padding,pts.max(axis=0)+padding
    @lru_cache(maxsize=30000)
    def sections(self,i,a,b,cargo):
        """Ordered local swept boxes avoid filling the empty inside corner of a dock arc."""
        if self.forward:
            seg=self.forward_segment(i,a,b)
            if seg is not None:
                return self.forward_sections(i,a,b,cargo,PEER_PADDING_M+self.forward_padding(i,seg,a,b,cargo))
        if not curved(a,b): return [self.bounds(i,a,b,cargo)]
        lo,hi=np.array(self.m.models[i]["bounds"])[:,:2]
        if cargo: lo=np.minimum(lo,cargo[:2]); hi=np.maximum(hi,cargo[2:4])
        corners=np.array([[x,y] for x in (lo[0],hi[0]) for y in (lo[1],hi[1])])
        pieces=[]
        for t in np.linspace(0,1,33):
            x,y,h=sample(a,b,t,self.pivots[i]); c,s=math.cos(h),math.sin(h)
            pieces.append(corners@np.array([[c,s],[-s,c]])+[x,y])
        parts=[]
        for j in range(0,32,4):
            v=np.vstack(pieces[j:j+5])
            parts.append((v.min(axis=0)-PEER_PADDING_M,v.max(axis=0)+PEER_PADDING_M))
        return parts

    def dock_pose_allowance(self,i,pose):
        # The future station keeps its lease for any orientation/position at
        # which the driving controller may report arrival. A measured held
        # robot instead reserves its actual pose and manipulation workspace.
        m=self.m
        if i in m.holds or not getattr(m,"goals",None): return 0.
        goal=m.goals[i]
        if (math.dist(pose[:2],m.xy(goal))>1.e-8 or
                abs(math.remainder(pose[2]-self.m.angle(goal[2]),2*math.pi))>1.e-8):
            return 0.
        from local_geometry import extent
        lo,hi=extent(m.models[i],self.cargo[i])
        radius=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
        return m.cfg["goal_tolerance_m"]+2*radius*math.sin(m.cfg["yaw_tolerance_rad"]/2)

    def clash(self,edges,tracking=0.,refine_final=True):
        if self.recovery_entries:
            # While an incumbent finishes an interrupted edge, reserve the actual
            # braked body as well as the nominal lattice WAIT in the new schedule.
            measured=list(edges)
            changed=False
            for i,(a,b) in enumerate(edges):
                stopped=self.recovery_wait(i,a,b)
                if stopped is not None:
                    measured[i]=(stopped,stopped)
                    changed=True
            if changed and self.broad_clash(measured,tracking): return True
        if not self.broad_clash(edges,tracking): return False
        if refine_final and self.terminal_shapes:
            from peer_geometry import final_pair_separated,handoff_pair_separated
            if final_pair_separated(self,edges,PEER_PADDING_M,tracking): return False
            if handoff_pair_separated(self,edges,PEER_PADDING_M,tracking): return False
        return True

    def broad_clash(self,edges,tracking=0.):
        allowance=[self.dock_pose_allowance(i,b) for i,(a,b) in enumerate(edges)]
        if self.body_clash(edges,tracking+sum(v for v,(a,b) in zip(allowance,edges) if tuple(a)==tuple(b))):
            return True
        # Apply docking uncertainty at the endpoint only, keeping the moving
        # portion of an already clear aisle available to the other vehicle.
        for i,((a,b),pad) in enumerate(zip(edges,allowance)):
            if pad and tuple(a)!=tuple(b):
                end=list(edges)
                end[i]=(b,b)
                peer=1-i
                at_rest=tuple(end[peer][0])==tuple(end[peer][1])
                if self.body_clash(end,tracking+pad+(allowance[peer] if at_rest else 0.)):
                    return True
        if all(allowance) and all(tuple(a)!=tuple(b) for a,b in edges):
            return self.body_clash([(b,b) for a,b in edges],tracking+sum(allowance))
        return False

    def authorized_padding(self,i,segment,a,b,cargo):
        base=self.forward_padding(i,segment,a,b,cargo)
        if i or len(self.terminal_shapes)!=2: return base
        from peer_geometry import handoff_tracking
        return handoff_tracking(self,i,segment,a,b,base)

    @lru_cache(maxsize=16000)
    def swept_parts(self,i,a,b,cargo,hull):
        straight=self.straight_polygon(i,a,b,cargo,hull)
        if straight is not None: return [straight]
        if a[:2]!=b[:2]: return None
        # Split the pivot into convex sectors. The enclosing axis-aligned
        # box joins corners from different headings and can close a free dock.
        from scipy.spatial import ConvexHull
        angle=math.remainder(b[2]-a[2],2*math.pi)
        radius=self.rotation_pivots[i]
        extra=0.
        if abs(abs(angle)-math.pi)<1.e-6:
            direction=self.turnaround(i,*a[:2],a[2],cargo)
            if not direction: return None
            angle=direction*math.pi
            extra=math.sqrt(2)*PIVOT_TRACK_M
        vertices=np.array(hull)
        vertices=np.vstack((vertices,vertices-[radius,0.]))
        n=max(1,math.ceil(abs(angle)/(math.pi/12)))
        # Every point on the arc is covered, including between sampled angles.
        pad=extra+np.linalg.norm(vertices,axis=1).max()*(1-math.cos(angle/(2*n)))
        padding=np.array([(x,y) for x in (-pad,pad) for y in (-pad,pad)])
        sectors=[]
        previous=None
        for h in np.linspace(a[2],a[2]+angle,n+1):
            cs,sn=math.cos(h),math.sin(h)
            points=vertices@np.array([[cs,sn],[-sn,cs]])+a[:2]
            if previous is not None:
                swept=(np.vstack((previous,points))[:,None,:]+padding).reshape(-1,2)
                polygon=ConvexHull(swept)
                sectors.append((swept[polygon.vertices],polygon.equations[:,:2]))
            previous=points
        return sectors

    def body_clash(self,edges,tracking=0.):
        shape=[]
        for i,(a,b) in enumerate(edges):
            parts=self.sections(i,tuple(a),tuple(b),self.cargo[i])
            work=self.workspace[i]
            shape.append(parts+([work] if work is not None else []))
        possible=any(np.all(l0<=h1+tracking) and np.all(l1<=h0+tracking)
                     for l0,h0 in shape[0] for l1,h1 in shape[1])
        if self.forward: return possible
        if not possible or any(w is not None for w in self.workspace):
            return possible
        pieces=[]
        for i,(a,b) in enumerate(edges):
            cargo=self.cargo[i]
            hull=self.transit_hulls.get((i,cargo))
            if hull is None:
                return True
            parts=self.swept_parts(i,tuple(a),tuple(b),cargo,hull)
            if parts is None: return True
            pieces.append(parts)
        for left,ln in pieces[0]:
            for right,rn in pieces[1]:
                axes=np.vstack((ln,rn,np.eye(2)))
                lp,rp=left@axes.T,right@axes.T
                clearance=(2*PEER_PADDING_M+tracking)*np.abs(axes).sum(axis=1)
                if not (np.any(lp.max(axis=0)+clearance+1.e-9<rp.min(axis=0))
                        or np.any(rp.max(axis=0)+clearance+1.e-9<lp.min(axis=0))):
                    return True
        return False
    def grid_clash(self,edges):
        # sections includes the forward follower's directional setback and the skid pivot.
        return self.clash([[self.m.holds[i] if i in self.m.holds else self.m.grid_pose(s)
                            for s in edge] for i,edge in enumerate(edges)])

    def pose_clash(self,poses,braking_from=None):
        if not self.clash([(p,p) for p in poses],refine_final=False): return False
        if any(w is not None for w in self.workspace): return True
        # For measured or predicted instantaneous poses, two broad boxes can
        # overlap only at their empty corners. Keep both full robot/load
        # rectangles and the original world-axis square safety margins.
        boxes=[]
        for i,(x,y,h) in enumerate(poses):
            lo,hi=np.array(self.m.models[i]["bounds"])[:,:2]
            c=self.cargo[i]
            if c:
                lo=np.minimum(lo,c[:2]); hi=np.maximum(hi,c[2:4])
            u,v=math.cos(h),math.sin(h)
            axes=np.array([[u,v],[-v,u]])
            boxes.append(((lo+hi)/2@axes+[x,y],(hi-lo)/2,axes))
        axes=np.vstack([box[2] for box in boxes])
        span=sum(np.abs(axes@rotation.T)@half for _,half,rotation in boxes)
        span+=2*PEER_PADDING_M*np.abs(axes).sum(axis=1)
        overlaps=bool(np.all(np.abs(axes@(boxes[0][0]-boxes[1][0]))<=span+1.e-9))
        if overlaps and getattr(self,"measured_terminal_pair",None) is not None:
            from peer_geometry import measured_pair_separated
            if measured_pair_separated(self,braking_from,poses,PEER_PADDING_M): return False
        return overlaps
    def independent_segments(self,paths):
        if self.cell_grid:
            return paths
        """Combine straight CBS edges only if both complete swept areas can be used in any order."""
        last=max(map(len,paths))-1
        if last<2: return paths
        def state(i,t):
            return paths[i][min(t,len(paths[i])-1)]
        def straight(i,first,end):
            moves=[(a,b) for a,b in ((state(i,t),state(i,t+1)) for t in range(first,end)) if a!=b]
            if any(abs(b[0]-a[0])+abs(b[1]-a[1])>1 for a,b in moves): return False
            if len(moves)<2: return True
            if any(a[2]!=b[2] for a,b in moves): return False
            dx,dy=(moves[0][1][k]-moves[0][0][k] for k in (0,1))
            return all((b[0]-a[0],b[1]-a[1])==(dx,dy) for a,b in moves)
        compact=[[path[0]] for path in paths]
        first=0
        while first<last:
            end=first+1
            for trial in range(first+2,min(last,first+self.m.max_straight_cells)+1):
                if not all(straight(i,first,trial) for i in range(2)): break
                # Bounds include skid pivot, held workspace, cargo and closed-loop tracking reserve.
                if self.grid_clash([(state(i,first),state(i,trial)) for i in range(2)]): break
                end=trial
            for i,path in enumerate(compact): path.append(state(i,end))
            first=end
        for path in compact:
            while len(path)>1 and path[-1]==path[-2]: path.pop()
        if self.m.holds: return compact
        return self.schedule_segments(paths,compact)

    def edge_model(self,i,a,b):
        drive=self.m.geometry[i]
        v,w=drive["linear_limit_m_s"],drive["angular_limit_rad_s"]
        turn=abs(math.remainder(b[2]-a[2],2*math.pi))
        distance=math.dist(a[:2],b[:2])
        if self.forward:
            segment=self.forward_segment(i,a,b)
            if segment is not None:
                angle,radius=segment[:2]
                if angle:
                    motion="rolling_turn" if radius else "pivot"
                    seconds=abs(angle)*max(1/self.m.turn_speed(i),radius/v)
                else:
                    motion="reverse" if radius<0 else "forward"
                    seconds=abs(radius)/v
                return (motion,self.cargo[i] is not None),seconds
        if curved(a,b):
            from dock_curve import trace,curve_speed_limits
            points=trace(tuple(a),tuple(b),self.pivots[i])
            linear_cap,curve_rate=curve_speed_limits(a,b,v,w)
            pivot=self.pivots[i]
            def axle(q):
                return q[0]+pivot*math.cos(q[2]),q[1]+pivot*math.sin(q[2])
            seconds=sum(max(math.dist(axle(p),axle(q))/linear_cap,
                            abs(math.remainder(q[2]-p[2],2*math.pi))/min(w,curve_rate))
                        for p,q in zip(points,points[1:]))
            motion="curve_exit" if a[1]<b[1] and turn>.002 else "curve_approach"
        elif turn>.01:
            seconds=max(distance/v,turn/w)
            motion="turn"
        else:
            seconds=distance/v
            motion="reverse" if (b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])<0 else "forward"
        return (motion,self.cargo[i] is not None),seconds

    def observe_edge(self,i,a,b,elapsed):
        key,nominal=self.edge_model(i,a,b)
        if nominal>0 and elapsed>0:
            history=self.edge_rates[i].setdefault(key,[])
            history.append(elapsed/nominal)
            del history[:-15]

    def schedule_segments(self,paths,original,replace_conflict=False):
        """Retime the two existing CBS routes when complete swept segments can be used in any order."""
        from heapq import heappop,heappush
        def delta(a,b): return tuple(y-x for x,y in zip(a,b))
        routes=[]
        for path in paths:
            route=[path[0]]
            first=0
            while first<len(path)-1:
                end=first+1
                direction=delta(path[first],path[end])
                if direction!=(0,0,0):
                    if direction[2]==0 and abs(direction[0])+abs(direction[1])==1:
                        while end+1<len(path) and end-first<self.m.max_straight_cells and delta(path[end],path[end+1])==direction:
                            end+=1
                    route.append(path[end])
                first=end
            routes.append(route)
        terminal=tuple(len(p)-1 for p in routes)
        # A provisional staging point does not complete the requested job. Its
        # owner continues paying waiting time until the shared approach clears.
        pending=[path[-1]!=goal and i not in self.m.holds
                 for i,(path,goal) in enumerate(zip(routes,self.m.goals))]
        def active_cost(at,lengths):
            return sum(staged or step<last for staged,step,last in zip(pending,at,lengths))
        if terminal[0]*terminal[1]>3000: return original
        @lru_cache(maxsize=None)
        def duration(i,a,b):
            if a==b: return 0.
            key,nominal=self.edge_model(i,self.m.grid_pose(a),self.m.grid_pose(b))
            rates=self.edge_rates[i].get(key,())
            return nominal*max(1.,float(np.median(rates))) if rates else 1.+nominal
        def cost_of_slot(edges,at,last):
            seconds=max(duration(i,*edge) for i,edge in enumerate(edges))
            weight=active_cost(at,last)
            if self.lanes[0] is not None and self.m.goals[0] in self.shuttle_berths and at[0]<last[0]:
                start,end=edges[0]
                if start==end:
                    # An idle shuttle postpones the next table handoff. In particular
                    # avoid parking halfway through its U-turn when both sweeps fit.
                    weight+=2 if start[2]%2 else 1
            # Count the entire predicted wait of each unfinished worker.
            wall_per_sim=getattr(self.m,"wall_per_sim",1.)
            idle=[max(0.,seconds-duration(i,*edges[i]))*wall_per_sim
                  for i in range(2) if at[i]<last[i] or pending[i]]
            return seconds*weight+4*sum(idle)
        previous={}
        distance={(0,0):0.}
        queue=[(0.,(0,0))]
        while queue:
            cost,at=heappop(queue)
            if cost!=distance[at]: continue
            if at==terminal: break
            for dh,dj in ((1,1),(1,0),(0,1)):
                nxt=(at[0]+dh,at[1]+dj)
                if any(v>lim for v,lim in zip(nxt,terminal)): continue
                edges=[(p[j],p[k]) for p,j,k in zip(routes,at,nxt)]
                value=cost+cost_of_slot(edges,at,terminal)
                if value>=distance.get(nxt,math.inf) or self.grid_clash(edges): continue
                distance[nxt]=value
                previous[nxt]=at
                heappush(queue,(value,nxt))
        if terminal not in previous: return original
        old=sum(cost_of_slot([(p[min(k,len(p)-1)],p[min(k+1,len(p)-1)]) for p in original],
                             (k,k),[len(p)-1 for p in original])
                for k in range(max(map(len,original))-1))
        if not replace_conflict and distance[terminal]>=old: return original
        order=[terminal]
        while order[-1]!=(0,0): order.append(previous[order[-1]])
        result=[[route[p[i]] for p in reversed(order)] for i,route in enumerate(routes)]
        for path in result:
            while len(path)>1 and path[-1]==path[-2]: path.pop()
        return result

    def set_lane(self,i,start,end,straight):
        self.recovery_entries.pop(i,None)
        self.dock_legs[i]=(start,end)
        self.lanes[i]=None
        self.segments[i]=(start,end) if straight else None

    def rejoin_cell(self,i,pose,cell):
        # Turns can use a neighbouring clear row. Resume the certified
        # interrupted edge, or snap the current rest pose in the coordinator.
        return cell

    def recovery_source(self,i,pose,a,b):
        from forward_drive import DockShift,dock_feedback
        snap=lambda p:self.m.snap(*p[:2],math.degrees(p[2]))
        source,end,current=snap(a),snap(b),snap(pose)
        if current==source: return current
        seg=self.forward_segment(i,a,b)
        if not isinstance(seg,DockShift) or current[2]!=end[2]: return None
        if abs(current[0]-end[0])+abs(current[1]-end[1])>1: return None
        if math.dist(pose[:2],b[:2])>self.m.grid/math.sqrt(2): return None
        hull=self.padded_hull(i,self.cargo[i],0.)[0]
        if dock_feedback(self.edge_samples(i,a,b),pose,hull)[4]>self.forward_padding(i,seg,a,b,self.cargo[i]):
            return None
        return current

    def recovery_wait(self,i,a,b):
        gate=self.recovery_entries.get(i)
        if gate and len(gate)>2 and tuple(a)==tuple(b)==self.m.grid_pose(gate[0]) and tuple(a)!=gate[2]:
            return gate[2]
        return None

    def entry_certified(self,i,pose,peer,source,q):
        """The measured body must be inside both the source cell and the next swept lease."""
        if self.m.snap(*pose[:2],math.degrees(pose[2]))!=source or not self.step(i,source,q): return False
        a,b=self.m.grid_pose(source),self.m.grid_pose(q)
        yaw_error=math.remainder(pose[2]-a[2],2*math.pi)
        if abs(yaw_error)>.14: return False
        primitive=self.forward_segment(i,a,b)
        h=a[2]
        if primitive[0] and a[:2]==b[:2]:
            # A nominal in-cell pivot reserves each intermediate orientation at its
            # centre. A braked skid base can already be inside that angular range.
            h+=primitive[0]*np.clip(yaw_error/primitive[0],0.,1.)
        hull=self.padded_hull(i,self.cargo[i],0.)[0]
        dc,ds=math.cos(pose[2])-math.cos(h),math.sin(pose[2])-math.sin(h)
        shift=np.subtract(pose[:2],a[:2])+hull@np.array([[dc,ds],[-ds,dc]])
        if np.max(np.abs(shift))>self.authorized_padding(i,primitive,a,b,self.cargo[i]): return False
        edges=[(a,b),(peer,peer)]
        return (not self.clash(edges if i==0 else edges[::-1]) and
                self.valid(i,*pose,.032,self.cargo[i],refine_pixels=True) and self.observed_clear(i,pose,pose))

    def alternate_entries(self,i,pose,peer,source,rejected):
        return frozenset(q for q in self.neighbors(i,source) if q not in (source,rejected)
                         and self.entry_certified(i,pose,peer,source,q))

    def braking_path(self,i,pose,v,w,segment=None,*,rolling_axle=None):
        from local_geometry import SERVICE_DECEL
        delay=self.m.cfg["sensor_timeout_s"]+1/15
        duration=delay+max(abs(v)/SERVICE_DECEL[i],abs(w)/self.m.geometry[i]["angular_limit_rad_s"]*.45)
        pivot=self.rotation_pivots[i] if abs(v)<.08 and abs(w)>.035 else self.pivots[i]
        if rolling_axle is not None:
            pivot=rolling_axle
        elif self.forward and abs(w)>1e-5:
            pivot=self.drive_axle(i,w)
            if getattr(segment,"base_ahead_m",0.):
                pivot=-segment.base_ahead_m
        x,y,h=pose
        # Approximate coast then uniform deceleration, capped by actual configured drive limits.
        effective=delay+(duration-delay)/2
        sweep=[]
        for t in np.linspace(0.,effective,9):
            angle=h+w*t
            if abs(w)<1e-5:
                dx,dy=v*t*math.cos(h),v*t*math.sin(h)
            else:
                dx=v/w*(math.sin(angle)-math.sin(h))
                dy=v/w*(math.cos(h)-math.cos(angle))
            sweep.append((x+dx+pivot*(math.cos(h)-math.cos(angle)),
                          y+dy+pivot*(math.sin(h)-math.sin(angle)),angle))
        return sweep

    def station_clear(self,i,a,b,region,*,tabletop=False):
        if region is None: return True
        parked=self.parked_regions.get(i)
        if parked and i in self.m.holds and math.dist(a[:2],b[:2])<.001:
            entry,parts=parked[:2]
            # Only UR5e's tabletop lease excludes the lower, vertically
            # separated chassis. Keep the complete envelope for both drives.
            if tabletop and len(parked)>3 and parked[3]: parts=parked[3]
            if all(math.dist(p[:2],entry[:2])<.01 and abs(math.remainder(p[2]-entry[2],2*math.pi))<.035 for p in (a,b)):
                # Include the allowed parked-pose drift as well as the normal peer padding.
                radius=parked[2] if len(parked)>2 else max(math.hypot(x,y) for x,y in self.m.models[i]["footprint"])
                pad=PEER_PADDING_M+.01+.035*radius
                return all(np.any(lo-pad>region[1]) or np.any(hi+pad<region[0]) for lo,hi in parts)
        return all(np.any(lo>region[1]) or np.any(hi<region[0])
                   for lo,hi in self.sections(i,tuple(a),tuple(b),self.cargo[i]))

    def observed_clear(self,i,a,b,check_station=True):
        stopped=self.recovery_wait(i,a,b)
        if stopped is not None and not self.observed_clear(i,stopped,stopped,check_station): return False
        if (i==1 and self.passage and getattr(self,"through_table2",True)
                and self.passage_distance(i,a,b,self.cargo[i])<self.passage["minimum_gap_m"]):
            return False
        if check_station and not self.station_clear(i,a,b,self.station_work): return False
        if not self.station_clear(i,a,b,self.workspace[1-i]): return False
        if not self.m.dynamic: return True
        halfcell=self.m.cell/2*abs(self.m.map.grid.axes[0]).sum()
        if self.forward and (seg:=self.forward_segment(i,a,b)) is not None:
            occupied=self.m.observation_centers(tuple(self.m.dynamic))
            regions=self.forward_sections(i,tuple(a),tuple(b),self.cargo[i],halfcell+self.forward_padding(i,seg,tuple(a),tuple(b),self.cargo[i]))
            return all(not np.any(np.all((occupied>=lo)&(occupied<=hi),axis=1)) for lo,hi in regions)
        if self.offset_pivot(i,tuple(a),tuple(b)):
            lo,hi=self.bounds(i,tuple(a),tuple(b),self.cargo[i])
            points=self.m.observation_centers(tuple(self.m.dynamic))
            return not np.any(np.all((points>=lo-halfcell)&(points<=hi+halfcell),axis=1))
        from local_geometry import extent,TRAVEL_PADDING,TURN_PADDING
        lo,hi=extent(self.m.models[i],self.cargo[i])
        lo,hi=lo.copy(),hi.copy()
        moving=math.dist(a[:2],b[:2])>.001
        bend=curved(a,b)
        angle=math.remainder(b[2]-a[2],2*math.pi)
        pad=TURN_PADDING if abs(angle)>.03 else TRAVEL_PADDING
        if not moving and abs(abs(angle)-math.pi)<1e-6:
            sign=self.turnaround(i,*a[:2],a[2],self.cargo[i])
            if not sign: return False
            angle=sign*math.pi
            pad+=PIVOT_TRACK_M
        if moving and not bend:
            dx,dy=b[0]-a[0],b[1]-a[1]
            if dx*math.cos(a[2])+dy*math.sin(a[2])>=0: lo[0]-=.13
            # The short reverse servo has no setback phase.
        obstacle=self.m.observation_centers(tuple(self.m.dynamic))
        pivot=self.rotation_pivots[i]
        count=1+max(1,math.ceil(math.dist(a[:2],b[:2])/.025),math.ceil(abs(angle)/.04))
        for t in np.linspace(0.,1.,count):
            x,y,h=sample(a,b,t,self.pivots[i]) if bend else (a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*angle)
            c,s=math.cos(h),math.sin(h)
            pts=(obstacle-[x,y])@np.array([[c,-s],[s,c]])
            cell=halfcell*(abs(c)+abs(s))
            back=pivot if abs(angle)>.03 and not bend else 0
            if np.any(np.all((pts>=lo-[max(back,0.),0]-pad-cell)&(pts<=hi+[max(-back,0.),0]+pad+cell),axis=1)): return False
        return True

    def step(self,i,s,q):
        if self.m.navigation_grid:
            for x,y,_ in (s,q):
                grid=self.m.navigation_grid
                if not (0<=x<grid.width and 0<=y<grid.height) or self.m.occupied_cells[y,x]:
                    return False
        if self.forward:
            if (self.cell_grid and i==1 and self.initial_egress_cell is not None and
                    s in self.initial_egress_rejected and s[:2]==q[:2] and s[2]!=q[2]): return False
            if q not in self.neighbors(i,s) or (i,self.cargo[i],s,q) in self.rejected_edges: return False
            gate=self.recovery_entries.get(i)
            if gate and s==gate[0] and q!=s and q not in gate[1]: return False
            a,b=self.m.grid_pose(s),self.m.grid_pose(q)
            return self.sweep(i,s,q,self.cargo[i]) and self.observed_clear(i,a,b)
        if i==0 and self.segments[i] is not None and s[:2]!=q[:2] and s[2]==q[2]:
            from planner import DIR
            dx,dy=DIR[s[2]]
            reverse=(q[0]-s[0])*dx+(q[1]-s[1])*dy<0
            if reverse:
                # Reserve room for the front axle and the tail to swing clear.
                # The cross-aisle journey is always driven forwards.
                body=self.m.models[i]["bounds"]
                retreat=max(abs(body[0][0]),body[1][0])+self.rotation_pivots[i]
                docks=[self.m.xy(d) for d in self.shuttle_berths]
                if not any(max(math.dist(self.m.xy(state),d) for state in (s,q))<=retreat
                           for d in docks): return False
        if q not in self.neighbors(i,s): return False
        pa,pb=self.m.grid_pose(s),self.m.grid_pose(q)
        return self.sweep(i,s,q,self.cargo[i]) and self.observed_clear(i,pa,pb)

    def clear(self,i,a,b):
        if i in self.m.holds: return a==b
        return True  # Dynamic hits are tested with the full oriented pose in step and the follower.
