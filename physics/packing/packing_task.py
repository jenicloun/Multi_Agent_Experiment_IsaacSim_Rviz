"""Independent coroutines sharing one grid CBS and actual PhysX bodies."""
import json
import math
import os
import time
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema
from articulation import ArmRig
from assets import CFG,ASSETS,EXACT,starts,kind,model,yaw_degrees,table_point,table_size,slot_height,shuttle_items
from coordinator import Coordinator,ZERO
from map_release import atomic
from grasp import Arm,UR_HOME,ur_setup,pick,place,place_batch,motion,fixed
from slot_pose import slot_target
from kinematics import matrix
from terminal_shapes import TerminalGeometry
from packing_layout import ARM_WORKSPACE_PAD

NAVIGATION_TRIALS=("grid-route","grid-retreat","grid-step","grid-turn-straight","grid-husky-drive","grid-husky-retreat")


class Packing:
    def __init__(self,stage,m,rigs,read):
        self.stage,self.m,self.rigs,self.read=stage,m,rigs,read
        self.pick_attempts=[]
        self.wall_wait=None
        self.handoff_hold=None
        self.handoff_stop=None
        self.final_geometry=TerminalGeometry(stage)
        m.carton_egress={}
        self.final_geometry_count=0
        self.jackal_forecast=None
        self.table2_targets=[]
        self.raw_handoffs={}
        self.paired_handoff={}
        self.box_waits={}
        self.continuous=(os.getenv("PACKING_TRIAL")=="grid-route" or
                         bool(CFG.get("corridor_passages")) and os.getenv("PACKING_TRIAL","all")=="all")
        if self.continuous:
            from swept_execution import SweptCoordinator
            self.core=SweptCoordinator(m)
        else:
            self.core=Coordinator(m)
        UsdGeom.Xform.Define(stage,"/Packing").GetPrim().GetReferences().AddReference(str(ASSETS/"packing.usda"))
        self.ur_base=ur_setup(stage,m.ready_joints[2])
        from clean_visuals import author
        author(stage,rigs[1].root,m.run)
        for name in CFG["cartons"]:
            label=stage.GetPrimAtPath("/Packing/"+name+"/label")
            if not label or label.HasAPI(UsdPhysics.CollisionAPI): raise ValueError(name+" 분류 표시 메쉬 확인 필요")
            UsdGeom.Imageable(label).MakeInvisible()
        self.links=[{p.GetName():str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(r.root))
                    if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() in m.models[i]["self_boxes"]}
                    for i,r in enumerate(rigs)]
        # For revolving wheel cylinders a rotated bounding box invents corners
        # up to sqrt(2) radii away. Bound the actual USD collision cylinders with
        # a circumscribed polygon at both caps. Mixed-shape links keep their boxes.
        self.wheel_geometry={}
        stage_cache=UsdGeom.XformCache()
        for name,path in self.links[0].items():
            if "wheel" not in name: continue
            body=stage.GetPrimAtPath(path)
            shapes=[prim for prim in Usd.PrimRange(body) if prim.HasAPI(UsdPhysics.CollisionAPI)]
            if not shapes or not all(prim.IsA(UsdGeom.Cylinder) for prim in shapes): continue
            vertices=[]
            for prim in shapes:
                cylinder=UsdGeom.Cylinder(prim)
                axis=str(cylinder.GetAxisAttr().Get())
                radial=[j for j in range(3) if j!="XYZ".index(axis)]
                radius=float(cylinder.GetRadiusAttr().Get())/math.cos(math.pi/32)
                half=float(cylinder.GetHeightAttr().Get())/2
                points=np.ones((64,4))
                angles=np.arange(32)*2*math.pi/32
                points[:,radial[0]]=np.tile(radius*np.cos(angles),2)
                points[:,radial[1]]=np.tile(radius*np.sin(angles),2)
                points[:,"XYZ".index(axis)]=np.repeat([-half,half],32)
                local=stage_cache.ComputeRelativeTransform(prim,body)[0]
                vertices.append(points@np.array(local))
            self.wheel_geometry[name]=np.vstack(vertices)
        for rig in rigs:
            for prim in Usd.PrimRange(stage.GetPrimAtPath(rig.root)):
                if prim.HasAPI(UsdPhysics.CollisionAPI) and any(s in str(prim.GetPath()) for s in ("finger","gripper_link")):
                    contact=PhysxSchema.PhysxCollisionAPI.Apply(prim)
                    contact.CreateContactOffsetAttr(.0015)
                    contact.CreateRestOffsetAttr(0.)
        self.owner={n:None for n in (*CFG["initial"],*CFG["cartons"])}
        for name in self.owner:
            prim=stage.GetPrimAtPath("/Packing/"+name)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
        self.location={n:cfg[0] for n,cfg in CFG["initial"].items()}
        self.location.update(dict.fromkeys(CFG["cartons"],"table1"))
        self.relay_slots=[None]*len(CFG["handoff"]["table1_slots"])
        self.deliveries={}
        self.direct_slots={}
        self.attachments={}
        self.nests={}
        from pxr import Gf
        # Removable table fixtures hold the open cartons steady during loading.
        for name in CFG["cartons"]:
            j=UsdPhysics.FixedJoint.Define(stage,"/Packing/Constraints/nest_"+name)
            j.CreateBody1Rel().SetTargets(["/Packing/"+name])
            j.CreateLocalPos0Attr(Gf.Vec3f(*starts()[name]))
            yaw=math.radians(yaw_degrees(name))/2
            j.CreateLocalRot0Attr(Gf.Quatf(math.cos(yaw),0,0,math.sin(yaw)))
            j.CreateLocalRot1Attr(Gf.Quatf(1.))
            self.nests[name]=str(j.GetPath())
        self.trial="all"
        self.offset={}
        self.arm_for={}
        self.ready={}
        self.assigned={b:spec["carrier"] for b,spec in CFG["cartons"].items()}
        self.confirmed_loads={}
        self.zones={}
        self.zone_waits={}
        self.policy=os.getenv("PACKING_POLICY","fifo")

        self.transported=set()
        self.handoffs={}
        self.placed_at={n:0. for n in self.location}
        self.direct_delivery_time=None
        self.jackal_departed=None
        from concurrent.futures import ThreadPoolExecutor
        self.ik_pool=ThreadPoolExecutor(max_workers=3,thread_name_prefix="packing_ik")
        self.ik_pending=set()
        self.ik_wall=[]
        self.drive_errors={}
        self.drive_windows={}
        self.drive_health={}
        self.active_legs={}
        self.verification_probe=False
        self.nav_check={}
        self.nav_requested={}
        self.table3_departure=None
        self.pivot_brakes={}
        self.nav_plan_count=0
        self.nav_joint_targets=None
        self.control_wall=[]
        self.scan_age=[]
        self.reverse_runs=[]
        self.last_sample=None
        self.control_period=[]
        self.last_control_wall=None
        self.arm_motion=[]
        self.drive_samples=deque(maxlen=360)
        self.loaded_motion=[]
        self.event_latency=[]
        self.recent={}
        self.timing=[]
        self.legs=[]
        self.wait_start={}
        self.locks={}
        self.events=[]
        self.actions=["READY"]*3
        self.unsafe=set()
        self.contact_at={}
        self.contact_manifolds={}
        self.now=0.
        self.packed=False
        self.contents_joints=[]
        self.lifted=set()
        self.scans=[None,None]
        self.phase="READY"
        self.detail=None
        self.worker_faults={}
        self.failed_work={}
        self.wait_views={}
        self.wait_evidence={}
        self.ledger_key=None
        self.state_seconds=[{},{}]
        self.active_at=None
        self.minimum=math.inf
        self.trajectory=[[],[]]
    @staticmethod
    def actor(i): return ("husky_panda","jackal_piper","ur5e")[i]
    def pose(self,path):
        p,q=self.read(path)
        return matrix(p,Rotation.from_quat([*q.GetImaginary(),q.GetReal()]))
    def contact(self,pair,t):
        for a,b in (pair,pair[::-1]):
            if a.startswith("/Packing/") and "/solid_" in a:
                self.recent[(a.split("/")[2],b)]=t
        ids=[next((n for n in ("husky_panda","jackal_piper","ur5e") if "/"+n+"/" in p),None) for p in pair]
        if all(ids) and ids[0]!=ids[1]: self.unsafe.add(pair)
        if ids==["jackal_piper","jackal_piper"] and any("/left_" in p for p in pair) and any("/right_" in p for p in pair):
            self.unsafe.add(pair)
        for a,b in (pair,pair[::-1]):
            if any("/"+n+"/" in a for n in ("husky_panda","jackal_piper","ur5e")) and ("/Packing/table" in b or "/barrier_B" in b):
                self.unsafe.add(pair)
        if pair in self.unsafe and str(pair) not in self.contact_at:
            self.contact_at[str(pair)]=t
            return True
        return False
    def touched(self,name,link):
        return any(n==name and ("/"+link+"/" in p or p.endswith("/"+link)) and self.now-t<.30 for (n,p),t in self.recent.items())
    def delay(self,dt):
        t=self.now+dt
        while self.now<t: yield
    def log(self,i,msg):
        if i in self.wait_start:
            since,why=self.wait_start.pop(i)
            self.timing.append(dict(robot=self.actor(i),reason=why,start=since,end=self.now,duration=self.now-since))
        if msg.startswith("WAIT"): self.wait_start[i]=(self.now,msg)
        self.actions[i]=msg
        self.events.append([round(self.now,3),self.actor(i),msg])
        print("PACKING",*self.events[-1],flush=True)
    def lock(self,i,key):
        if key in self.locks and self.locks[key]!=i: self.log(i,"WAIT "+key)
        while key in self.locks and self.locks[key]!=i: yield
        self.locks[key]=i
    def wait_location(self,i,name,location):
        if self.location[name]!=location or self.owner[name] is not None: self.log(i,"WAIT release "+name+" "+location)
        while self.location[name]!=location or self.owner[name] is not None: yield

    def unavailable_box_items(self,workers):
        """Stop a failed trial once every remaining worker needs a lost delivery."""
        if not self.worker_faults or self.ik_pending:
            return []
        if self.actor(2) in self.worker_faults and 2 not in workers:
            pending=[i for i in (0,1) if i in workers]
            if pending and all(self.actions[i].startswith("WAIT_BOX_READY") for i in pending):
                boxes=[box for box,owner in self.assigned.items()
                       if any(owner==self.actor(i) for i in pending) and box not in self.transported]
                if boxes and all(box not in self.ready for box in boxes):
                    return sorted(boxes)
        carrier={"table2":self.actor(0),"table3":self.actor(1)}
        missing={name for name,(origin,_,_) in CFG["initial"].items()
                 if carrier.get(origin) in self.worker_faults and name not in self.raw_handoffs
                 and self.location[name] not in {"table1","handoff",*CFG["cartons"]}}
        if not missing:
            return []
        for i in (0,1):
            if i not in workers: continue
            if not self.actions[i].startswith("WAIT_BOX_READY"):
                return []
            boxes=[b for b,owner in self.assigned.items()
                   if owner==self.actor(i) and b not in self.transported]
            if not boxes or any(b in self.ready or not missing.intersection(CFG["cartons"][b]["slots"])
                                for b in boxes):
                return []
        if 2 in workers and self.actions[2]!="WAIT table1 미분류 물체 해제":
            owners=set((self.zone_waits.get(2,("",None))[0] or "").split(", "))
            # Sorting already considered every available item. An owner that
            # must stay parked until its impossible box is ready also retains
            # its lease, even when that owner's own equipment is healthy.
            permanent={self.actor(i) for i in (0,1) if i in self.m.holds and self.stopped(i)
                       and (self.actor(i) in self.worker_faults or i in workers)}
            if not self.actions[2].startswith("WAIT 인계 팔") or not owners.issubset(permanent):
                return []
        return sorted(missing)

    def revise(self,changed=None):
        # Use the measured stopped chassis after the arms shift the center of mass.
        # Re-anchor and cancel all reservations before any peer resumes.
        for i in self.m.holds:
            self.m.holds[i]=self.poses[i]
        self.core.last=self.now
        self.core.current_poses=self.poses
        if changed is not None and self.continuous and self.core.live_jobs and self.core.continue_peer(self.now,self.poses,changed):
            return
        if changed is not None and self.m.retain_peer and not self.continuous:
            from retained_route import retain
            if retain(self.core,self.now,self.poses,changed): return
        self.core.stop(self.now,"TASK_RESERVATION_CHANGED")
    def at_dock(self,i,target,tolerance=.020,goal_pose=None):
        from local_geometry import DOCK_HEADING_TOLERANCE
        p=self.poses[i]
        dock=self.m.docks[i][target] if goal_pose is None else goal_pose
        if self.continuous:
            dock=self.m.jobs[self.actor(i)]["work_poses_map"][target]
            return (math.dist(p[:2],dock[:2])<tolerance and
                    abs(math.remainder(p[2]-math.radians(dock[2]),2*math.pi))<DOCK_HEADING_TOLERANCE)
        if (self.trial in ("grid-step","grid-husky-drive") and target=="grid_step"
                or self.trial=="grid-husky-retreat" and target=="reverse_limit"):
            from dock_reentry import reached
            return reached(self.m,p,self.m.snap(*dock),i)
        if (self.m.navigation_grid and target==self.m.jobs[self.actor(i)]["start_dock"]
                and i in self.m.holds and not any(leg["robot"]==self.actor(i) for leg in self.legs)):
            dock=self.m.starts[i]
        return (self.m.snap(p[0],p[1],math.degrees(p[2]))==self.m.snap(*dock)
                and math.dist(p[:2],dock[:2])<tolerance
                and abs(math.remainder(p[2]-math.radians(dock[2]),2*math.pi))<DOCK_HEADING_TOLERANCE)

    def final_components(self,i,box):
        roots=[self.rigs[i].root]
        for item in ([box] if isinstance(box,str) else box or []):
            if item not in CFG["cartons"]:
                if not self.attachments.get(item): raise ValueError("missing physical attachment "+item)
                roots.append("/Packing/"+item)
                continue
            box=item
            contents=list(CFG["cartons"][box]["slots"])
            if any(self.location.get(item)!=box for item in contents):
                raise ValueError("incomplete physical carton contents")
            roots.extend("/Packing/"+name for name in (box,*contents))
        return roots,self.final_geometry.capture(roots,self.pose(self.rigs[i].base),self.pose)

    def measure_final_pair(self):
        from peer_geometry import can_measure_final_pair
        env=self.m.envelopes
        env.measured_terminal_pair=None
        if not can_measure_final_pair(env,self.poses): return
        shapes=[]
        for i in range(2):
            held=[name for name,owner in self.owner.items() if owner==self.actor(i)]
            if (bool(held)!=(env.cargo[i] is not None) or len(held)>1
                    or any(not self.attachments.get(name) for name in held)):
                return
            try:
                _,parts=self.final_components(i,held[0] if held else None)
            except (RuntimeError,ValueError):
                return
            shapes.append(parts)
        env.measured_terminal_pair=(id(env),tuple(map(tuple,self.poses)),
                                   tuple(env.terminal_shapes[i] for i in range(2)),shapes)

    def capture_final_geometry(self,i,box=None):
        env=self.m.envelopes
        env.terminal_shapes.pop(i,None)
        try:
            roots,parts=self.final_components(i,box)
        except (RuntimeError,ValueError) as exc:
            # Keep the existing full-body reservation if the detailed occupancy
            # cannot be proven from this run's scene.
            return dict(unavailable=str(exc))
        self.final_geometry_count+=1
        filename=f"final-colliders-{self.final_geometry_count:03}-{self.actor(i)}.npz"
        np.savez_compressed(self.m.run/filename,*parts)
        env.terminal_shapes[i]=(env.cargo[i],parts)
        return dict(file=filename,roots=roots,components=len(parts),sim_s=self.now)

    def capture_box_wait(self,i):
        """Reserve measured stationary links and held cargo at the actual wait berth."""
        env=self.m.envelopes
        held=[name for name,owner in self.owner.items() if owner==self.actor(i)]
        evidence=self.capture_final_geometry(i,held)
        if "unavailable" in evidence: return evidence
        parts=env.terminal_shapes[i][1]
        x,y,yaw=self.poses[i]
        c,s=math.cos(yaw),math.sin(yaw)
        rotation=np.array([[c,s],[-s,c]])
        bounds=[]
        tabletop=[]
        radius=0.
        for vertices in parts:
            xy=vertices[:,:2]
            world=xy@rotation+[x,y]
            bounds.append((world.min(0),world.max(0)))
            if vertices[:,2].max()>=table_size("table1")[2]-ARM_WORKSPACE_PAD:
                tabletop.append(bounds[-1])
            radius=max(radius,float(np.linalg.norm(xy,axis=1).max()))
        env.parked_regions[i]=((x,y,yaw),bounds,radius,tabletop)
        return evidence
    def stopped(self,i):
        rig=self.rigs[i]
        speeds=rig.arm.view.get_dof_velocities().numpy()[0]
        return bool(max(abs(speeds[rig.arm.names.index(j)]) for j in rig.drives)<.35)
    def measure_travel_shape(self,i,loaded,normal):
        m=self.m
        m.envelopes.set_travel_load(i,loaded)
        radius=max(math.hypot(*p) for p in m.models[i]["footprint"])
        cargo=[]
        low_shapes=[]
        height_shapes=[]
        furniture_top=CFG["table_size"][2]+.035
        base=self.pose(self.rigs[i].base)
        def include(vertices):
            cargo.extend(vertices[:,:2])
            height=vertices@base[2,:3]+base[2,3]
            height_shapes.append(np.column_stack((vertices[:,:2],height)))
            if np.min(height)<=furniture_top:
                low_shapes.extend(vertices[:,:2])
        for item in ([loaded] if isinstance(loaded,str) else loaded or []):
            corners=np.array([[x,y,z,1.] for x in (-.5,.5) for y in (-.5,.5) for z in (0.,1.)])
            if kind(item)=="carton":
                verts=np.vstack([v for v,_ in model("carton")])
                corners[:,:3]=(corners[:,:3]+[.5,.5,0])*np.ptp(verts,axis=0)+verts.min(axis=0)
            else:
                corners[:,:3]*=CFG["objects"][kind(item)]["size"]
            rel=np.linalg.inv(self.pose(self.rigs[i].base))@self.pose("/Packing/"+item)
            include((rel@corners.T)[:3].T)
        if cargo or normal or m.envelopes.cell_grid:
            if cargo: radius=max(radius+.025,float(np.linalg.norm(cargo,axis=1).max()))
            # Include the actual pose of the arms and cameras during loaded travel.
            boxes=m.models[i]["self_boxes"]
            for link,geoms in self.links[i].items():
                rel=np.linalg.inv(self.pose(self.rigs[i].base))@self.pose(geoms)
                if i==0 and link in self.wheel_geometry:
                    include((rel@self.wheel_geometry[link].T)[:3].T)
                    continue
                for center,half in boxes[link]:
                    vertices=np.array([[*(np.array(center)+np.array(half)*[a,b,c]),1.]
                        for a in (-1,1) for b in (-1,1) for c in (-1,1)])
                    include((rel@vertices.T)[:3].T)
            xy=np.array(cargo)
            low=np.array(low_shapes) if low_shapes else np.zeros((1,2))
            m.envelopes.cargo[i]=tuple([*xy.min(axis=0),*xy.max(axis=0),*low.min(axis=0),*low.max(axis=0)])
            m.envelopes.register_low_geometry(i,m.envelopes.cargo[i],low_shapes)
            if self.links[i].keys()>=m.models[i]["self_boxes"].keys():
                m.envelopes.register_transit_geometry(i,m.envelopes.cargo[i],xy)
                if m.envelopes.tables:
                    m.envelopes.table_sections[i,m.envelopes.cargo[i]]=m.envelopes.tables.sections(height_shapes)
        if self.continuous:
            if not hasattr(m,"navigation_parts"): m.navigation_parts={}
            _,parts=self.final_components(i,loaded)
            m.navigation_parts[i]=parts
            if EXACT:
                # These are the active physical colliders of every rigid body,
                # the payload and any carton contents in the same physics tick.
                env=m.envelopes
                points=np.vstack(parts)[:,:2]
                low=np.vstack([v[:,:2] for v in parts if v[:,2].min()<=furniture_top])
                bound=tuple([*points.min(0),*points.max(0),*low.min(0),*low.max(0)])
                env.cargo[i]=bound
                env.register_transit_geometry(i,bound,points,complete=True)
                env.register_low_geometry(i,bound,low)
                env.table_sections[i,bound]=env.tables.sections(parts)
            if self.core.live_jobs:
                if not hasattr(m,"shape_files"): m.shape_files=[None,None]
                self.final_geometry_count+=1
                stem=f"travel-shape-{self.final_geometry_count:03}-{i}"
                bound=m.envelopes.cargo[i]
                np.savez_compressed(m.run/(stem+".npz"),*parts)
                atomic(m.run/(stem+".json"),dict(cargo_bounds=bound,scene_hull=bool(EXACT),
                       load=loaded,travel_axle_m=m.envelopes.pivots[i],
                       low_hull=m.envelopes.loaded_hulls[i,bound].tolist(),
                       transit_hull=m.envelopes.transit_hulls[i,bound],
                       table_sections=m.envelopes.table_sections[i,bound]))
                m.shape_files[i]=stem
            else:
                np.savez_compressed(m.run/f"nav-colliders-{i}.npz",*parts)
        return radius,cargo

    def travel(self,i,target,loaded=None,ready_to_ship=None,grid_step=False,step_goal=None):
        m=self.m
        start=m.snap(*self.poses[i][:2],math.degrees(self.poses[i][2]))
        if grid_step:
            options=[q for q in m.envelopes.neighbors(i,start) if q[:2]!=start[:2]]
            if step_goal is None:
                endpoint,=options
            else:
                endpoint=min(options,key=lambda cell:math.dist(cell[:2],step_goal[:2]))
            goal_pose=[*m.xy(endpoint),math.degrees(m.angle(endpoint[2]))]
            self.nav_requested[self.actor(i)]=endpoint
            m.navigation_step_edges[i]=(start,endpoint)
        else:
            goal_pose=m.docks[i][target]
            endpoint=m.snap(*goal_pose)
        if i in m.holds and self.at_dock(i,target,goal_pose=goal_pose) and self.stopped(i):
            self.log(i,"DOCK_CONFIRMED "+target)
            return
        normal=i==0 and target in ("husky_table1","husky_table2")
        panda=self.arms[0][0] if normal else None
        navigation_trial=self.trial in NAVIGATION_TRIALS
        initial_drive=(self.continuous and not loaded and not any(leg["robot"]==self.actor(i) for leg in self.legs))
        panda_target=({n:self.m.ready_joints[0][n] for n in panda.chain.names}
                      if normal and (navigation_trial or initial_drive) else panda.rest if normal else None)
        if normal and not (navigation_trial or initial_drive):
            # Joint targets stay attached to base_link throughout a drive.
            # The task may change to a world-frame manipulation target at rest.
            if not self.stopped(i): raise ValueError("Husky 이동 자세 점검 전 정차 미확인")
            measured=panda.rig.read()
            if max(abs(measured[n]-v) for n,v in panda.rest.items())>.045:
                yield from self.stow([panda])
        self.log(i,"CBS "+target)
        self.rigs[i].park(False)
        m.envelopes.terminal_shapes.pop(i,None)
        m.envelopes.parked_regions={j:r for j,r in m.envelopes.parked_regions.items() if j!=i}
        m.holds.pop(i,None)
        m.goals[i]=endpoint
        m.dock_requested_at[i]=self.now
        m.envelopes.cargo[i]=None
        m.envelopes.workspace[i]=None
        carton_trip=target.startswith(("pickup_box","husky_pickup_box"))
        if carton_trip:
            carton=target[target.index("box"):]
            if carton not in self.ready or self.assigned.get(carton)!=self.actor(i) or carton in self.transported:
                raise ValueError("상자 준비·배정 확인 전 인출 요청 "+carton)
            if EXACT and self.continuous:
                from carton_egress import pickup_snapshot
                try: m.carton_egress[i]=pickup_snapshot(self,i,carton,target)
                except (ValueError,RuntimeError) as exc:
                    m.carton_egress[i]=dict(pickup=target,unavailable=str(exc))
        else:
            m.carton_egress.pop(i,None)
        if isinstance(loaded,str) and loaded in CFG["cartons"]:
            required=1 if i==0 else 2
            if self.owner[loaded]!=self.actor(i) or len(self.attachments.get(loaded,[]))!=required:
                raise ValueError("상자 지지 확인 전 주행 "+loaded)
            carton_trip=True
        mode="GRID_STEP" if grid_step else "TABLE_TRANSFER" if normal else "CARTON_ROUTE" if carton_trip else "DIRECT_ROUTE"
        self.log(i,mode+" "+target)
        m.envelopes.set_lane(i,start,endpoint,normal)
        if self.continuous and i==1:
            m.envelopes.through_table2=m.envelopes.crosses_table_passage(self.poses[i][0],goal_pose[0])
        radius,cargo=self.measure_travel_shape(i,loaded,normal)
        if isinstance(loaded,str) and loaded in CFG["cartons"] and i in self.zones:
            # stow() completed before travel. The measured loaded hull and its
            # braking sweep now cover the chassis, wrists and carton every tick.
            if (i,m.envelopes.cargo[i]) not in m.envelopes.transit_hulls:
                raise ValueError("적재 조작 영역 해제 전 실제 외곽 누락")
            self.zones.pop(i)
            self.log(i,"BOX_WORKSPACE_CLEARED "+loaded)
        m.radii[i]=radius+m.cfg["tracking_margin_m"]
        from departure_execution import open_first_trip
        if not self.continuous: open_first_trip(self,i,target,start)
        self.revise(i)
        from local_geometry import extent
        lo,hi=extent(m.models[i],m.envelopes.cargo[i])
        leg=dict(robot=self.actor(i),dock=target,mode=mode.lower(),
                 load=loaded,travel_axle_m=m.envelopes.pivots[i],footprint_xy=[lo.tolist(),hi.tolist()],cargo_bounds=m.envelopes.cargo[i],
                 scene_hull=bool(EXACT and self.continuous),
                 transit_hull=m.envelopes.transit_hulls.get((i,m.envelopes.cargo[i])),
                 table_sections=m.envelopes.table_sections.get((i,m.envelopes.cargo[i])),
                 low_hull=m.envelopes.loaded_hulls[i,m.envelopes.cargo[i]].tolist() if cargo else None,
                 start_s=self.now,start_pose=list(self.poses[i]),first_motion_s=None,
                 lane_y=m.xy(endpoint)[1] if normal else None,
                 panda_joint_target=panda_target,
                 max_panda_joint_error_rad=0.,nominal_dock=None if grid_step else m.jobs[self.actor(i)]["work_poses_map"].get(target,goal_pose),
                 snapped_dock=goal_pose,grid_goal=endpoint,
                 max_base_lateral_m=0.,
                 max_cruise_lateral_m=0.,end_s=None)
        if isinstance(loaded,str) and (target in ("husky_final","jackal_final") and loaded in CFG["cartons"]
                                      or i==0 and target=="husky_table1" and loaded in self.table2_targets):
            leg["terminal_geometry"]=self.capture_final_geometry(i,loaded)
        self.legs.append(leg)
        self.active_legs[i]=leg
        if self.continuous:
            from swept_execution import DOCK_SEQUENCE
            requested=(target,) if self.core.live_jobs else DOCK_SEQUENCE[i]
            if self.core.live_jobs:
                self.core.targets[i]=target
                self.core.finished[i]=False
            first_visit=len(self.core.visits[i])
            self.nav_requested[self.actor(i)]=requested
            leg["mode"]="swept_cardinal_corridor"
            while not self.core.finished[i] or not self.stopped(i):
                if math.dist(self.poses[i][:2],leg["start_pose"][:2])>.035 and leg["first_motion_s"] is None:
                    leg["first_motion_s"]=self.now
                yield
            leg["dock_visits"]=self.core.visits[i][first_visit:]
            if [v["dock"] for v in leg["dock_visits"]]!=list(requested):
                raise ValueError(self.actor(i)+" 실측 도크 방문 순서 오류")
            leg.update(end_s=self.now,measured_dock=list(self.poses[i]))
            for visit in leg["dock_visits"]:
                if visit["position_error_m"]>.001:
                    from feedback_guard import note
                    note(self,i,"position","stopped_in_dock",dock=visit["dock"],
                         distance_m=visit["position_error_m"],yaw_rad=visit["yaw_error_rad"])
            self.active_legs.pop(i)
            if self.presentation: self.presentation.remove(self,i)
            m.holds[i]=self.poses[i]
            self.rigs[i].park(True)
            if self.core.live_jobs: self.core.targets[i]=None
            self.log(i,("DOCK_CONFIRMED "+target) if self.core.live_jobs else "DONE")
            return
        if navigation_trial:
            from grid_connectivity import inspect_start
            if grid_step:
                clear=m.envelopes.sweep(i,start,endpoint,m.envelopes.cargo[i])
                report=dict(reachable_goal=bool(clear),only_edge=[start,endpoint],diagnostic="single_grid_edge")
            else:
                report=inspect_start(m,i,start,endpoint)
            self.nav_check[self.actor(i)]=dict(report,dock=target,start=list(start),goal=list(endpoint))
            atomic(m.run/"grid-connectivity.json",self.nav_check)
            if self.trial=="grid-husky-retreat":
                from grid_connectivity import reachable_reverse_limit
                from planner import DIR
                if report["reachable_goal"]: raise ValueError("해당 도크로 가는 정상 경로가 있어 부분 후진 진단이 필요하지 않습니다")
                full_goal=endpoint
                endpoint=reachable_reverse_limit(m,i,start,report["component"])
                if endpoint==start: raise ValueError("실측 형상으로 후진 가능한 셀이 없습니다")
                dx,dy=DIR[start[2]]
                m.navigation_step_edges[i]=((endpoint[0]+dx,endpoint[1]+dy,start[2]),endpoint)
                m.goals[i]=endpoint
                target="reverse_limit"
                goal_pose=[*m.xy(endpoint),math.degrees(m.angle(endpoint[2]))]
                leg.update(dock=target,mode="reverse_limit",mission_goal=full_goal,grid_goal=endpoint,
                           lane_y=m.xy(endpoint)[1],nominal_dock=None,snapped_dock=goal_pose)
                self.nav_requested[self.actor(i)]=endpoint
                m.envelopes.set_lane(i,start,endpoint,True)
                self.log(i,"CBS_REVERSE_LIMIT "+str(endpoint))
                self.revise(i)
            elif not report["reachable_goal"]:
                leg["failure"]=dict(t=self.now,reason="NO_STATIC_ROUTE",pose=self.poses[i])
                self.active_legs.pop(i)
                m.holds[i]=self.poses[i]
                m.goals[i]=start
                self.rigs[i].park(True)
                self.revise(i)
                self.log(i,"GRID_ROUTE_UNREACHABLE "+target)
                return
        if m.envelopes.forward and start!=endpoint and self.stopped(i):
            exits=[(q,bool(m.envelopes.sweep(i,start,q,m.envelopes.cargo[i]))) for q in
                   m.envelopes.neighbors(i,start) if q!=start]
            if not any(ok for q,ok in exits):
                leg["blocked_departure"]=dict(start=start,requested=endpoint,
                    candidate_edges=[dict(to=q,static_clear=ok) for q,ok in exits])
                leg["failure"]=dict(t=self.now,reason="NO_STATIC_EXIT",pose=self.poses[i])
                self.active_legs.pop(i,None)
                m.holds[i]=self.poses[i]
                m.goals[i]=start
                self.rigs[i].park(True)
                raise ValueError(f"NO_STATIC_EXIT {start} {target} · 출발 후보 {len(exits)}개 모두 충돌")
        final_unload=target in ("husky_final","jackal_final")
        required=m.cfg["goal_tolerance_m"] if final_unload or normal else .020
        if m.envelopes.cell_grid: required=min(required,m.grid/4)
        motion_threshold=.035
        if grid_step:
            start_center=np.asarray(m.xy(start))
            direction=(np.asarray(m.xy(endpoint))-start_center)/m.grid
            normal_axis=np.array([-direction[1],direction[0]])
            initial=np.asarray(leg["start_pose"][:2])
            # The settled base can start near either edge of its first cell.
            # The neighboring centre may be less than 35 mm from that feedback.
            expected_along=float((np.asarray(goal_pose[:2])-initial)@direction)
            motion_threshold=min(motion_threshold,expected_along/2)
            witness=dict(start_cell=start,goal_cell=endpoint,measured_start=initial.tolist(),
                         predicted_center_distance_m=m.grid,expected_along_from_start_m=expected_along,
                         max_cross_track_m=float(abs((initial-start_center)@normal_axis)))
            leg["grid_step_feedback"]=witness
        while not (self.at_dock(i,target,required,goal_pose) and self.stopped(i)):
            if "turn_straight_prefix" in leg:
                from navigation_checkpoint import confirm_stop
                yield from confirm_stop(self,leg)
                return
            if "retreat_prefix" in leg:
                from departure_execution import finish_braking
                yield from finish_braking(self,leg)
                return
            if grid_step:
                cross=abs(float((np.asarray(self.poses[i][:2])-start_center)@normal_axis))
                witness["max_cross_track_m"]=max(witness["max_cross_track_m"],cross)
                if cross>m.grid/2: raise ValueError("한 셀 직선 시험에서 예약 행·열 이탈")
            if normal:
                q=panda.rig.read()
                joint_error=max(abs(q[n]-v) for n,v in panda_target.items())
                leg["max_panda_joint_error_rad"]=max(leg["max_panda_joint_error_rad"],joint_error)
                if joint_error>.09: raise ValueError(f"Panda 차체 기준 운반 자세 이탈 {joint_error:.3f} rad")
            if ready_to_ship is not None and ready_to_ship():
                # Invalidate the staging reservation and brake before replanning from measured feedback.
                m.holds[i]=self.poses[i]
                self.revise()
                self.rigs[i].park(True)
                while not self.stopped(i): yield
                self.revise()
                self.active_legs.pop(i,None)
                leg.update(end_s=self.now,redirected_to=ready_to_ship(),stop_pose=list(self.poses[i]))
                self.log(i,"STAGING_REDIRECT "+ready_to_ship())
                return
            displacement=math.dist(self.poses[i][:2],leg["start_pose"][:2])
            if displacement>motion_threshold and leg["first_motion_s"] is None:
                leg["first_motion_s"]=self.now
            if (i==1 and target=="jackal_final" and self.jackal_departed is None
                    and displacement>.10 and self.poses[i][1]>leg["start_pose"][1]+.06):
                self.jackal_departed=self.now
                self.log(i,"BOX_DEPARTED "+loaded)
            if normal and self.core.plan and self.core.slot < len(self.core.plan[i])-1:
                a,b=self.core.plan[i][self.core.slot:self.core.slot+2]
                deviation=abs(self.poses[i][1]-leg["lane_y"])
                leg["max_base_lateral_m"]=max(leg["max_base_lateral_m"],deviation)
                if abs(a[1]-leg["lane_y"])<.04 and a[1]==b[1] and a[2]==b[2] and a[0]!=b[0]:
                    leg["max_cruise_lateral_m"]=max(leg["max_cruise_lateral_m"],deviation)
            yield
        self.active_legs.pop(i,None)
        leg.update(end_s=self.now,measured_dock=list(self.poses[i]))
        if grid_step:
            measured=np.asarray(self.poses[i][:2])
            along=float((measured-initial)@direction)
            cell=m.snap(*measured,math.degrees(self.poses[i][2]))
            cross=abs(float((measured-start_center)@normal_axis))
            witness.update(measured_end=measured.tolist(),measured_end_cell=cell,measured_along_m=along,
                           max_cross_track_m=max(witness["max_cross_track_m"],cross),
                           stopped=self.stopped(i))
            if (cell!=endpoint or along<=0 or cross>m.grid/2 or not leg.get("wheel_feedback")
                    or not witness["stopped"]):
                raise ValueError("한 셀 실제 도착·바퀴·정차 피드백 미충족")
            witness["verified"]=True
        if final_unload or target.endswith(("park","wait","finished")): self.rigs[i].park(True)
        m.holds[i]=self.poses[i]
        m.goals[i]=endpoint
        self.revise(i)
        yield from self.delay(.55)
        if not self.stopped(i):
            raise ValueError(self.actor(i)+" 도킹 후 정지 피드백 실패")
    def husky_drive_check(self):
        m=self.m
        home=tuple(m.jobs[self.actor(0)]["start_grid"])
        mission_goal=m.snap(*m.docks[0]["husky_table1"])
        for goal in (mission_goal,home):
            yield from self.travel(0,"grid_step",grid_step=True,step_goal=goal)
            leg=self.legs[-1]
            if not leg.get("grid_step_feedback",{}).get("verified"):
                raise ValueError("Husky 한 셀 바퀴 피드백 또는 정차 미확인")
        if tuple(self.legs[-1]["grid_goal"])!=home:
            raise ValueError("Husky 출발 셀 복귀 미확인")

    def check_passage(self):
        env=self.m.envelopes
        leg=self.active_legs.get(1)
        if not leg or not env.passage: return
        if self.continuous and not getattr(env,"through_table2",True):
            return
        left,right,top=env.table_edges
        extension=env.passage["gate_extension_m"]
        lo,hi=leg["footprint_xy"]
        reach=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))+.18
        x=self.poses[1][0]
        if x+reach<left-extension or x-reach>right+extension: return
        signs=np.array([[a,b,c] for a in (-1.,1.) for b in (-1.,1.) for c in (-1.,1.)])
        best=math.inf
        witness=None
        def observe(name,transform,vertices):
            nonlocal best,witness
            xyz=vertices@transform[:3,:3].T+transform[:3,3]
            if xyz[:,0].max()<left-extension or xyz[:,0].min()>right+extension: return
            clearance=float(xyz[:,1].min()-top)
            if clearance<best: best,witness=clearance,name
        boxes=self.m.models[1]["self_boxes"]
        for link,path in self.links[1].items():
            transform=self.pose(path)
            for center,half in boxes[link]: observe(link,transform,center+signs*np.asarray(half))
        for name,owner in self.owner.items():
            if owner!=self.actor(1): continue
            vertices=np.vstack([v for v,_ in model(kind(name))])
            observe(name,self.pose("/Packing/"+name),vertices)
        if witness is None: return
        proof=dict(sim_s=self.now,minimum_m=best,body=witness,base_pose=self.poses[1],
                   load=leg["load"],epoch=self.core.epoch if self.core.plan else None,slot=self.core.slot if self.core.plan else None)
        if best<leg.get("table2_gap",{}).get("minimum_m",math.inf): leg["table2_gap"]=proof
        with (self.m.run/"table2_gap.jsonl").open("a") as stream:
            print(json.dumps(proof),file=stream)
        if best<env.passage["minimum_gap_m"]:
            raise ValueError(f"Jackal table2 실제 통과 이격 미달 {witness} {best:.3f} m")

    def on_table(self,name,offset):
        return matrix([*table_point(name,offset),table_size(name)[2]+.001],
                      Rotation.from_euler("z",CFG["table_yaw_deg"],degrees=True))
    def released(self,name,location,i):
        if location=="handoff":
            if name in self.deliveries: raise ValueError("중복 인계 "+name)
            if self.owner[name] is not None or name in self.attachments:
                raise ValueError("그리퍼 해제 전 인계 "+name)
            self.raw_handoffs[name]=dict(actor=self.actor(i),sim_s=self.now,
                xyz=self.pose("/Packing/"+name)[:3,3].tolist(),support="table1",released=True)
            self.deliveries[name]=self.actor(i)
        self.location[name]=location
        self.placed_at[name]=self.now
        self.log(i,"RELEASED "+name+" "+location)
    def operation(self,i,targets):
        self.m.envelopes.terminal_shapes.pop(i,None)
        # Reserve the planar sweep from the stopped chassis to all current TCP goals.
        points=np.array([self.poses[i][:2],*[t[:2,3] for t in targets]])
        self.m.envelopes.workspace[i]=(points.min(axis=0)-ARM_WORKSPACE_PAD,points.max(axis=0)+ARM_WORKSPACE_PAD)
        core=self.core
        if self.continuous and core.live_jobs and i in self.m.holds:
            # Block and braking sweeps consult this lease on every wheel tick.
            # Publishing an arm workspace does not revoke the peer's whole route.
            return
        if i in self.m.holds and core.plan and len(core.plan[i])==1:
            peer_path=core.plan[1-i]
            peer_edges=zip(peer_path[core.slot:],peer_path[core.slot+1:])
            stationary=(tuple(self.poses[i]),tuple(self.poses[i]))
            edges=[*peer_edges,(peer_path[-1],peer_path[-1])]
            if all(not self.m.envelopes.clash([edge,stationary] if i else [stationary,edge]) for edge in edges):
                self.m.holds[i]=self.poses[i]
                return
        self.revise(i)
    def together(self,*jobs):
        active=list(jobs)
        try:
            while active:
                for w in active.copy():
                    try: next(w)
                    except StopIteration: active.remove(w)
                if active: yield
        finally:
            for job in active: job.close()
    def mobile(self,i):
        if i==0: yield from self.shuttle()
        else: yield from self.jackal()
        self.log(i,"DONE")
    def region(self,i,targets):
        points=[a.tcp_world()[:2,3] for a in self.arms[i]]+[p[:2,3] for p in targets]
        clearance=ARM_WORKSPACE_PAD
        return np.min(points,axis=0)-clearance,np.max(points,axis=0)+clearance

    def zone_owners(self,i,region):
        arms=[self.actor(j) for j,other in self.zones.items() if j!=i
                and np.all(region[0]<=other[1]) and np.all(other[0]<=region[1])]

        if i==2:
            for j,rig in enumerate(self.rigs):
                sweep=self.m.envelopes.braking_path(j,self.poses[j],rig.forward_speed,rig.yaw_rate)
                if any(not self.m.envelopes.station_clear(j,p,q,region,tabletop=True) for p,q in zip(sweep,sweep[1:])):
                    if self.actor(j) not in arms: arms.append(self.actor(j))
        return arms

    def overlap_section(self,i,region):
        intersections=[]
        for j,other in self.zones.items():
            lo,hi=np.maximum(region[0],other[0]),np.minimum(region[1],other[1])
            if i!=j and np.all(lo<=hi):
                intersections.append(f"{self.actor(j)} map XY {lo.round(3).tolist()}~{hi.round(3).tolist()}")
        return ", ".join(intersections) or f"map XY {region[0].round(3).tolist()}~{region[1].round(3).tolist()}"

    def zone_free(self,i,region):
        return not self.zone_owners(i,region)

    def zone(self,i,targets):
        region=self.region(i,targets)
        announced=False
        while owners:=self.zone_owners(i,region):
            self.zone_waits[i]=(", ".join(owners),self.overlap_section(i,region))
            if not announced:
                self.log(i,"WAIT 다른 팔이 겹치는 작업 공간에서 후퇴")
                announced=True
            yield
        self.zone_waits.pop(i,None)
        self.zones[i]=region
        if i<2: self.operation(i,targets)
        else:
            self.m.envelopes.station_work=region
            # An earlier planner snapshot may still supply its non-overlapping
            # prefix. The dispatcher checks the active edge and braking sweep
            # against the live UR lease before it issues wheel commands.

    def clear_zone(self,i):
        self.zones.pop(i,None)
        if i==2:
            self.m.envelopes.station_work=None
            if self.core.temp_holds and not self.core.retained:
                from retained_route import retain
                held=next(iter(self.core.temp_holds))
                retain(self.core,self.now,self.poses,held)
            if self.core.plan is None and self.core.pending is None:
                self.core.attempted=None
        if i<2:
            previous=self.m.envelopes.workspace[i]
            self.m.envelopes.workspace[i]=None
            if self.continuous and self.core.live_jobs: return
            if previous is not None and (self.core.pending or self.core.resource_wait or
                                         (not self.core.plan and 1-i not in self.m.holds)):
                self.revise(i)

    def grid_drive_trial(self):
        # Only the destination is specified. The production planner reserves every edge.
        m=self.m
        x,y,h=m.snap(*m.starts[1])
        from planner import DIR
        dx,dy=DIR[h]
        next_heading=(h+1)%4
        nx,ny=DIR[next_heading]
        target=(x+7*dx+3*nx,y+7*dy+3*ny,next_heading)
        m.docks[1]["grid_probe"]=[*m.xy(target),math.degrees(m.angle(next_heading))]
        yield from self.stow(self.arms[1])
        yield from self.travel(1,"grid_probe")

    def roundtrip_trial(self):
        # Two measured shuttle cycles before bringing the second base into
        # the active timetable. Use the same drive and manipulation entry points.
        arm=self.arms[0]
        for target in ("husky_table1","husky_table2"):
            yield from self.travel(0,target)
        name=shuttle_items(self.policy)[0]
        dst=self.pose("/Packing/"+name)
        yield from self.zone(0,[dst])
        yield from pick(self,name,arm)
        yield from self.stow(arm)
        self.clear_zone(0)
        for target in ("husky_table1","husky_table2"):
            yield from self.travel(0,target,name)
        yield from self.zone(0,[dst])
        yield from place(self,name,arm,dst,"table2")
        self.released(name,"table2",0)
        yield from self.stow(arm)
        self.clear_zone(0)
        self.log(0,"ROUNDTRIP_VERIFIED "+name)

    def shuttle(self):
        arm=self.arms[0]
        todo=self.table2_targets
        for index,name in enumerate(todo):
            start=self.m.jobs[self.actor(0)]["start_dock"]
            source=start if index==0 and start=="husky_table2_start" else "husky_table2"
            first_pick=bool(EXACT and self.continuous and self.core.live_jobs and index==0)
            if first_pick:
                self.rigs[0].park(True)
                if 0 not in self.m.holds or not self.stopped(0):
                    raise ValueError("Panda 첫 집기 전 Husky 정차 미확인")
                self.log(0,"PICK_AT_FIXED_START "+name)
            else:
                yield from self.travel(0,source)
            yield from self.zone(0,[self.pose("/Packing/"+name)])
            yield from pick(self,name,arm)
            if first_pick and (self.owner[name]!=self.actor(0) or not self.attachments.get(name)):
                raise ValueError("첫 물체 파지·들기 확인 전 Husky 출발 요청 "+name)
            yield from self.stow(arm)
            self.clear_zone(0)
            yield from self.travel(0,"husky_table1",name)
            slots=CFG["handoff"]["table1_slots"]
            def available():
                return next((k for k,xy in enumerate(slots) if self.relay_slots[k] is None
                             and tuple(xy) not in self.direct_slots),None)
            slot=available()
            if slot is None: self.log(0,"WAIT_HANDOFF_SLOT table1 공용 인계 위치 사용 중")
            while slot is None:
                yield
                slot=available()
            self.relay_slots[slot]=name
            dst=self.on_table("table1",slots[slot])
            rim=self.offset[name][0][:2,3]
            yaw=math.radians(CFG["table_yaw_deg"]-90)-math.atan2(rim[1],rim[0])
            dst[:3,:3]=Rotation.from_euler("z",yaw).as_matrix()
            yield from self.zone(0,[dst])
            yield from place(self,name,arm,dst,"table1")
            self.released(name,"handoff",0)
            if index+1<len(todo) or self.handoff_stop is None:
                yield from self.stow(arm)
            elif not any(self.assigned.get(b)==self.actor(0) for b in self.ready):
                from panda_motion import clear_for_sorter
                yield from clear_for_sorter(self,arm[0],name)
            self.clear_zone(0)
        self.m.envelopes.cargo[0]=None
        self.rigs[0].park(True)
        self.m.holds[0]=self.poses[0]
        received={n for n,r in self.raw_handoffs.items() if r["actor"]==self.actor(0)}
        if received!=set(todo): raise ValueError("table2 인계 이력 불일치 "+str(received))
        if self.handoff_hold is None: self.handoff_hold=tuple(self.poses[0])
        self.log(0,"HOLD_HANDOFF_DOCK husky_table1")
        yield from self.ship(0)

    def jackal(self):
        arms=self.arms[1]
        slots=CFG["handoff"]["jackal_slots"]
        for batch in CFG["handoff"]["jackal_batches"]:
            jobs=[(n,a) for n,a in zip(batch,arms) if n is not None]
            names=[n for n,_ in jobs]
            yield from self.travel(1,"table3")
            yield from self.zone(1,[self.pose("/Packing/"+n) for n in names])
            self.log(1,"DIRECT_PICK_BEGIN "+" ".join(names))
            yield from self.together(*(pick(self,n,[a]) for n,a in jobs))
            if any(self.owner[n]!=self.actor(1) or n not in self.lifted or not self.attachments.get(n) for n in names):
                raise ValueError("Piper 양팔 파지 또는 들어올림 미확인")
            self.log(1,"STOW_LOADED "+" ".join(names))
            from initial_forecast import carry_joints
            yield from motion(self,[(arm,carry_joints(arm)) for arm in arms])
            self.clear_zone(1)
            yield from self.travel(1,"jackal_direct",names)
            needed={tuple(slots[n]) for n in names}
            def occupied():
                relay={tuple(xy) for xy,item in zip(CFG["handoff"]["table1_slots"],self.relay_slots) if item}
                return bool(needed & (relay | self.direct_slots.keys()))
            if occupied(): self.log(1,"WAIT_HANDOFF_SLOT table1 공용 인계 위치 사용 중")
            while occupied(): yield
            self.direct_slots.update((tuple(slots[n]),n) for n in names)
            targets=[self.on_table("table1",slots[n]) for n in names]
            for dst in targets: dst[:3,:3]=Rotation.from_euler("z",CFG["handoff"]["paired_release_yaw_deg"],degrees=True).as_matrix()
            yield from self.zone(1,targets)
            if len(jobs)>1:
                yield from place_batch(self,jobs,targets)
            else:
                name,arm=jobs[0]
                yield from place(self,name,[arm],targets[0],"table1")
            for name in names:
                self.released(name,"handoff",1)
                if len(jobs)>1:
                    proof=self.paired_handoff["items"][name]
                    proof["handoff_s"]=self.now
                    self.raw_handoffs[name].update(released_s=proof["released_s"],
                        open_feedback_s=proof["open_feedback_s"],settled_s=proof["settled_s"])
            yield from self.stow(arms)
            if batch is CFG["handoff"]["jackal_batches"][-1] and CFG.get("piper_wait_joints"):
                commands=[]
                for arm in arms:
                    side=arm.tcp.split("_")[0]
                    target={**arm.rest,**{f"{side}_joint{n}":q for n,q in CFG["piper_wait_joints"].items()}}
                    commands.append((arm,target))
                yield from motion(self,commands)
            self.clear_zone(1)
            self.m.envelopes.cargo[1]=None
        self.direct_delivery_time=self.now
        self.log(1,"DIRECT_DELIVERY_COMPLETE")
        yield from self.ship(1)

    def ship(self,i):
        actor=self.actor(i)
        def available(): return next((b for b in self.ready if self.assigned.get(b)==actor),None)
        self.rigs[i].park(True)
        # Wheel braking and arm retraction must finish at the actual work berth
        # before the stationary box wait starts. Retain the dock reservation.
        handoff=self.handoff_hold is not None if i==0 else self.direct_delivery_time is not None
        dock="husky_table1" if i==0 else "jackal_direct"
        if handoff:
            while not self.stopped(i):
                if not self.at_dock(i,dock):
                    raise ValueError("박스 대기 전 제동 중 도크 이탈 "+actor)
                yield
            if not self.at_dock(i,dock):
                raise ValueError("박스 대기 시작 도크 이탈 "+actor)
        entry=tuple(self.poses[i])
        self.m.holds[i]=entry
        def joints():
            q=self.rigs[i].arm.read()
            return [float(q[n]) for arm in self.arms[i] for n in arm.chain.names]
        wait=dict(start_s=self.now,dock=dock if handoff else None,entry=entry,arm_entry=joints(),
                  max_translation_m=0.,max_yaw_rad=0.,max_joint_rad=0.,end_s=None)
        self.box_waits[actor]=wait
        if handoff or not available():
            # The inbound grant contains the cargo. At rest the peer must see the
            # measured stowed arms and empty grippers at this same pose.
            if self.continuous: self.measure_travel_shape(i,None,False)
            wait["parked_geometry"]=self.capture_box_wait(i)
            if self.continuous and "file" not in wait["parked_geometry"]:
                raise ValueError("인계 대기 점유 확인 실패 "+actor)
            if not available(): self.log(i,"WAIT_BOX_READY 담당 박스의 물체 해제 및 UR5e 퇴각")
        while not available():
            yield
            drift=math.dist(entry[:2],self.poses[i][:2])
            angle=abs(math.remainder(entry[2]-self.poses[i][2],2*math.pi))
            wait["max_translation_m"]=max(wait["max_translation_m"],drift)
            wait["max_yaw_rad"]=max(wait["max_yaw_rad"],angle)
            delta=max(abs(a-b) for a,b in zip(wait["arm_entry"],joints(),strict=True))
            wait["max_joint_rad"]=max(wait["max_joint_rad"],delta)
            if drift>.01 or angle>.035 or delta>.045 or i not in self.m.holds or not self.stopped(i):
                from feedback_guard import held_excursion
                held_excursion(self,i,wait,drift,angle,delta)
            elif wait.pop("excursion_started_s",None) is not None:
                wait["settled_again_s"]=self.now
        if "excursion_started_s" in wait:
            raise ValueError("박스 인수 전 정지 자세 재확인 실패 "+actor)
        wait.update(end_s=self.now,exit=list(self.poses[i]),box=available(),ready_s=self.ready[available()])
        # Each owner proceeds on its own ready event and the measured workspace lock.
        name=available()
        self.event_latency.append(dict(actor=actor,box=name,ready_s=self.ready[name],eligible_s=self.now,
                                       jackal_departure_s=self.jackal_departed))
        dock=("pickup_" if i else "husky_pickup_")+name
        if handoff and self.at_dock(i,dock) and self.stopped(i):
            wait["same_berth"]=True
            if EXACT and self.continuous:
                # There is no travel() to publish the loaded-exit forecast here.
                from carton_egress import pickup_snapshot
                self.m.carton_egress[i]=pickup_snapshot(self,i,name,dock)
            self.log(i,"PICK_FROM_HELD_DOCK "+name)
        else:
            if handoff and CFG["handoff"].get("paired_at_table1"):
                raise ValueError(actor+" 인계 및 회수 도크 불일치")
            wait["same_berth"]=False
            yield from self.travel(i,dock)
        self.m.envelopes.parked_regions.pop(i,None)
        arms=self.arms[i]
        yield from self.zone(i,[self.pose("/Packing/"+name)])
        if i==0 and self.handoff_stop:
            self.handoff_stop["pickup_start_s"]=self.now
        yield from pick(self,name,arms)
        if i==0 and self.handoff_stop:
            self.handoff_stop["lifted_s"]=self.now
        yield from self.stow(arms,name)
        yield from self.travel(i,"jackal_final" if i else "husky_final",name)
        self.clear_zone(i)
        spec=CFG["final_slots"][actor]
        target=self.on_table("table3",spec["xy"])
        target[:3,:3]=Rotation.from_euler("z",spec["yaw_deg"],degrees=True).as_matrix()
        yield from self.zone(i,[target])
        yield from place(self,name,arms,target,"table3")
        self.released(name,"table3",i)
        yield from self.stow(arms)
        self.handoffs[name]=dict(carrier=actor,slot=target[:3,3].tolist(),
                                 supported_released_at_s=self.placed_at[name],arm_retracted_at_s=self.now)
        self.transported.add(name)
        self.clear_zone(i)
        self.m.envelopes.cargo[i]=None
        self.handoffs[name]["terminal_geometry"]=self.capture_final_geometry(i)
        self.rigs[i].park(True)
        self.m.holds[i]=self.poses[i]
        self.revise(i)

    def loaded_carton_trial(self,i,box):
        self.check_contents(box)
        initial={n:self.pose("/Packing/"+n)[:3,3] for n in CFG["cartons"][box]["slots"]}
        yield from self.delay(.20)
        if any(np.linalg.norm(self.pose("/Packing/"+n)[:3,3]-xyz)>.002 for n,xyz in initial.items()):
            raise ValueError("단독 운반 시험의 초기 내용물 불안정")
        for n in initial:
            self.contents_joints.append(fixed(self,box+"_"+n,"/Packing/"+box,"/Packing/"+n))
        self.assigned[box]=self.actor(i)
        self.ready[box]=self.now
        self.log(i,"DIAGNOSTIC_PRELOADED "+box)
        yield from self.ship(i)
        self.check_contents(box)
        if box not in self.transported or self.owner[box] is not None or self.location[box]!="table3":
            raise ValueError("단독 적재 상자 해제 실패")
        self.log(i,"DIAGNOSTIC_DELIVERED "+box)

    def empty_handle(self,name):
        arms=self.arms[1]
        if not self.at_dock(1,"pickup_"+name) or not self.stopped(1):
            raise ValueError("빈 상자 검사 도크 미도착")
        initial=self.pose("/Packing/"+name)
        self.operation(1,[initial])
        self.log(1,"EMPTY_CARTON_PROBE "+name)
        yield from pick(self,name,arms)
        yield from self.stow(arms,name)
        yield from place(self,name,arms,initial,"table1")
        self.released(name,"table1",1)
        yield from self.stow(arms)
        self.log(1,"EMPTY_CARTON_RELEASED "+name)
    def stow(self,arms,loaded=None):
        if loaded and loaded.startswith("box"):
            from grasp import to
            # Move both targets with the carton frame at fixed handle spacing.
            base=self.pose(self.rigs[arms[0].i].base)
            relative=np.linalg.inv(base)@self.pose("/Packing/"+loaded)
            from carton_egress import carry_position
            relative[:3,3]=carry_position(arms[0].i)
            yield from to(self,arms,[base@relative@offset for offset in self.offset[loaded]])
            relative=np.linalg.inv(base)@self.pose("/Packing/"+loaded)
            if np.linalg.norm(relative[:2,3])+np.linalg.norm(CFG["carton_size"][:2])/2>.87:
                raise ValueError(loaded+" 양팔 운반 예약 반경 초과")
        else: yield from motion(self,[(a,a.rest) for a in arms])
    def sorting(self):
        pending=[n for n in CFG["initial"] if n!="parts"]
        if self.trial=="tape-stack":
            if not self.verification_probe: raise ValueError("테이프 단독 진단은 실제 작업과 분리")
            pending=[self.stack_probe_item]
        arm=self.arms[2]
        while pending:
            available=[n for n in pending if self.location[n] in ("table1","handoff") and self.owner[n] is None]
            if not available:
                self.log(2,"WAIT table1 미분류 물체 해제")
                while not any(self.location[n] in ("table1","handoff") and self.owner[n] is None for n in pending): yield
                continue
            def box_for(n): return next(k for k,v in CFG["cartons"].items() if n in v["slots"])
            def priority(n):
                # Only break equal handoff times with the configured policy.
                box=box_for(n)
                if self.policy=="tape-first": rank=int(box!="box2")
                elif self.policy=="finish-first":
                    rank=sum(self.location[item]!=box for item in CFG["cartons"][box]["slots"])
                else: rank=0
                return (self.placed_at[n],rank,n)
            def sort_space(n):
                b=box_for(n)
                return [self.pose("/Packing/"+n),self.pose("/Packing/"+b)@slot_target(b,n)]
            def support_ready(n):
                box=box_for(n)
                support=CFG["cartons"][box].get("stacked_on",{}).get(n)
                return support is None or self.location[support]==box and self.owner[support] is None
            feasible=[n for n in available if support_ready(n) and self.zone_free(2,self.region(2,sort_space(n)))]
            if not feasible:
                owners={owner for n in available for owner in self.zone_owners(2,self.region(2,sort_space(n)))}
                blocked=[f"{n} {self.overlap_section(2,self.region(2,sort_space(n)))}" for n in available if support_ready(n)]
                supports=[CFG["cartons"][box_for(n)]["stacked_on"][n] for n in available if not support_ready(n)]
                self.zone_waits[2]=(", ".join(sorted(owners)) or None," / ".join(blocked or supports))
                reason="WAIT 인계 팔이 해당 물체·상자 작업 공간에서 후퇴" if blocked else "WAIT_STACK "+" ".join(supports)
                if self.actions[2]!=reason: self.log(2,reason)
                yield
                continue
            self.zone_waits.pop(2,None)
            name=min(feasible,key=priority)
            box=box_for(name)
            target=self.pose("/Packing/"+box)@slot_target(box,name)
            yield from self.zone(2,[self.pose("/Packing/"+name),target])
            self.log(2,"SORT "+name+" "+box)
            yield from pick(self,name,arm)
            # pick() returned after a measured 75 mm lift. The arm's swept
            # region remains held through place and retreat; only slot ownership changes.
            if name in self.relay_slots: self.relay_slots[self.relay_slots.index(name)]=None
            if name in self.direct_slots.values():
                del self.direct_slots[tuple(CFG["handoff"]["jackal_slots"][name])]
            yield from place(self,name,arm,target,CFG["cartons"][box].get("stacked_on",{}).get(name,box))
            self.location[name]=box
            self.log(2,"RELEASED "+name+" "+box)
            yield from self.stow(arm)
            self.clear_zone(2)
            pending.remove(name)
            if all(self.location[n]==box and self.owner[n] is None for n in CFG["cartons"][box]["slots"]):
                stable={n:self.pose("/Packing/"+n)[:3,3] for n in CFG["cartons"][box]["slots"]}
                yield from self.delay(.20)
                if any(np.linalg.norm(self.pose("/Packing/"+n)[:3,3]-p)>.002 for n,p in stable.items()):
                    raise ValueError(box+" 포장 전 내용물 움직임")
                self.check_contents(box)
                weights=[CFG["carton_mass"]]
                positions=[np.array([0.,0.,CFG["carton_size"][2]/2])]
                inv=np.linalg.inv(self.pose("/Packing/"+box))
                for n in stable:
                    spec=CFG["objects"][kind(n)]
                    weights.append(spec["mass"])
                    positions.append((inv@self.pose("/Packing/"+n)@np.array([0,0,spec["size"][2]/2,1]))[:3])
                self.confirmed_loads[box]=dict(mass_kg=sum(weights),estimated_com_m=np.average(positions,axis=0,weights=weights).tolist())
                self.log(2,f"ASSIGNED {box}={self.assigned[box]}")
                for item in CFG["cartons"][box]["slots"]:
                    self.contents_joints.append(fixed(self,box+"_"+item,"/Packing/"+box,"/Packing/"+item))
                self.ready[box]=self.now
                self.log(2,"READY_FOR_TRANSPORT "+box)
                # Give the released reservation's awakened waiter its dispatch turn.
                # Otherwise this generator can reacquire a second, overlapping workspace
                # in the very same tick, ahead of a carrier already waiting for this box.
                buyer=next(i for i in range(2) if self.actor(i)==self.assigned[box])
                if pending and self.actions[buyer].startswith("WAIT_BOX_READY"):
                    yield
        self.packed=len(self.ready)==2
        self.log(2,"DONE")
    def check_contents(self,only=None):
        seen=set()
        for box,c in CFG["cartons"].items():
            if only and box!=only: continue
            for other in set(CFG["initial"])-set(c["slots"]):
                local=np.linalg.inv(self.pose("/Packing/"+box))@self.pose("/Packing/"+other)
                if np.all(np.abs(local[:2,3])<np.asarray(CFG["carton_size"][:2])/2) and -.003<=local[2,3]<CFG["carton_size"][2]:
                    raise ValueError(box+" 미지정 내용물 "+other)
            occupied=[]
            for name,xy in c["slots"].items():
                rel=np.linalg.inv(self.pose("/Packing/"+box))@self.pose("/Packing/"+name)
                if (name in seen or self.owner[name] is not None or self.location[name]!=box or
                    np.linalg.norm(rel[:3,3]-[*xy,slot_height(box,name)])>.022):
                    raise ValueError("포장 수량·슬롯 피드백 실패 "+name)
                vertices=np.vstack([v for v,_ in model(kind(name))])@rel[:3,:3].T+rel[:3,3]
                lo,hi=vertices.min(axis=0),vertices.max(axis=0)
                inner=np.array(CFG["carton_size"][:2])/2-CFG["carton_wall"]
                if np.any(lo[:2]<-inner-.0015) or np.any(hi[:2]>inner+.0015) or lo[2]<-.001 or hi[2]>CFG["carton_size"][2]:
                    raise ValueError(box+" 내부에서 벗어난 물체 "+name)
                if any(np.all(hi>v+.001) and np.all(lo<w-.001) for v,w in occupied):
                    raise ValueError(box+" 적재 슬롯 겹침 "+name)
                occupied.append((lo,hi))
                seen.add(name)
        if not only and seen!=set(CFG["initial"])-{"parts"}: raise ValueError("포장 목록 불일치")
    def brake_grid_pivots(self,commands):
        """Brake the actual wheels once per booked in-cell turn before applying yaw torque."""
        if not self.core.plan or not self.m.envelopes.cell_grid:
            self.pivot_brakes.clear()
            return commands
        result=list(commands)
        slot=self.core.slot
        key=(len(self.core.history),slot)
        for i,path in enumerate(self.core.plan):
            previous=self.pivot_brakes.get(i)
            if previous and previous[0]!=key:
                self.pivot_brakes.pop(i)
                previous=None
            if not commands[i][1] or slot+1>=len(path): continue
            a,b=path[slot:slot+2]
            if a[:2]!=b[:2] or a[2]==b[2] or (previous and previous[1]): continue
            rig=self.rigs[i]
            half_track=self.m.geometry[i]["track_m"]/2
            speed=math.hypot(rig.forward_speed,rig.lateral_speed)+abs(rig.yaw_rate)*half_track
            # A rolling entry at 10 mm/s put the loaded base outside the first
            # turn. Engage the brake for at least one feedback sample, then
            # release as soon as wheel and chassis measurements settle.
            ready=previous is not None and speed<=.003 and self.stopped(i)
            self.pivot_brakes[i]=(key,ready)
            if not ready: result[i]=(0.,0.)
            if previous is not None and not ready: continue
            event="pivot_braked" if ready else "pivot_brake_requested"
            cell=self.m.snap(*a[:2],math.degrees(a[2]))
            if i==1 and self.table3_departure and self.table3_departure["phase"]=="retreat":
                from departure_execution import record
                record(self,event,turn_cell=cell,rolling_m_s=speed)
            self.core.event(self.now,f"{event.upper()} {self.actor(i)} {cell} rolling_m_s={speed:.6f}")
        return result

    def drive(self,i,rig,command):
        leg=self.active_legs.get(i)
        if leg is not None and i not in self.m.holds and self.phase=="ACTIVE":
            if abs(command[0])+abs(command[1])>.001:
                rig.park(False)
            elif (self.core.plan is None or i in self.core.temp_holds) and self.stopped(i):
                rig.park(True)
        moving=leg is not None and self.phase=="ACTIVE" and self.core.plan and not rig.parked and (
                abs(command[0])>.045 or abs(command[1])>.15)
        if moving:
            window=self.drive_windows.get(i)
            if window is None:
                self.drive_windows[i]=(self.now,tuple(self.poses[i]),[float(rig.angles[k]) for k in rig.drives])
            elif self.now-window[0]>=1.2:
                _,start,angles=window
                pose=self.poses[i]
                if math.dist(start[:2],pose[:2])<.009 and abs(math.remainder(pose[2]-start[2],2*math.pi))<.025:
                    wheel=max(abs(float(rig.angles[k])-v) for k,v in zip(rig.drives,angles))
                    health="DRIVE_NO_WHEEL_RESPONSE" if wheel<.025 else "DRIVE_BASE_STALLED"
                    if self.drive_health.get(i)!=health:
                        leg.setdefault("drive_faults",[]).append(dict(t=self.now,state=health,wheel_delta_rad=wheel,
                                                                     chassis_delta_m=math.dist(start[:2],pose[:2])))
                    self.drive_health[i]=health
                else: self.drive_health.pop(i,None)
                self.drive_windows.pop(i,None)
        else:
            self.drive_windows.pop(i,None)
            self.drive_health.pop(i,None)
        if leg is not None and self.phase=="ACTIVE" and self.core.plan and i not in self.m.holds:
            leg.setdefault("reservation_epoch",self.core.epoch)
            if abs(command[0])+abs(command[1])>.01 and not rig.parked and "first_command" not in leg:
                leg["first_command"]=dict(t=self.now,cmd=command,epoch=self.core.epoch,slot=self.core.slot,
                                          base_pose=self.poses[i],wheel_rad=[float(rig.angles[k]) for k in rig.drives])
        try:
            pivot_center=None
            if self.continuous and any(command):
                k=self.core.indices[i]
                if (not self.core.plan or k>=len(self.core.blocks[i]) or
                        command!=self.core.current_cmd[i] or self.core.indices[1-i]<self.core.gates[i][k]):
                    raise ValueError("실행 궤적 예약과 바퀴 명령 불일치")
                block=self.core.blocks[i][k]
                if command[0] and command[0]*block.gear<=0: raise ValueError("예약한 전후진 방향 불일치")
                if not block.gear: pivot_center=self.core.pivot_refs[i]
            elif self.m.envelopes.cell_grid and (command[0] or command[1]):
                path=self.core.plan[i] if self.core.plan else []
                slot=self.core.slot
                edge=(path[slot],path[slot+1]) if slot+1<len(path) else None
                if i==1 and edge:
                    from departure_execution import authorize_wheels
                    authorize_wheels(self,edge,command)
                segment=self.m.envelopes.forward_segment(i,*edge) if edge else None
                if segment is None or segment==(0.,0.) or (command[0] and (segment[0] or command[0]*segment[1]<=0.)):
                    raise ValueError(f"속도 명령과 예약한 격자 간선의 방향 불일치 {command} {edge}")
                if segment[0]:
                    pivot_center=path[slot][:2]
            if self.presentation:
                self.presentation.update(self,i,leg,command,rig.parked)
                if leg and any(command) and not rig.parked:
                    leg.setdefault("wheel_issue_wall_ns",time.time_ns())
            rig.drive(command,pivot_center)
            if (self.phase=="ACTIVE" and self.m.envelopes.cell_grid and rig.parked and i in self.m.holds
                    and any(l["robot"]==self.actor(i) and l.get("measured_dock") for l in self.legs)):
                rig.hold_dock()
                if round(self.now*60)%12==0:
                    speeds=rig.arm.view.get_dof_velocities().numpy()[0]
                    with (self.m.run/"dock_brake_trace.jsonl").open("a") as trace:
                        print(json.dumps(dict(t=self.now,robot=self.actor(i),action=self.actions[i],
                            anchor=rig.brake_pose,pose=self.poses[i],wheel_anchor=rig.brake_angles,
                            wheel={n:rig.angles[n] for n in rig.drives},
                            wheel_velocity={n:float(speeds[rig.arm.names.index(n)]) for n in rig.drives},
                            contacts=[pair for pair,t in self.recent.items()
                                      if self.now-t<.2 and "/"+self.actor(i)+"/" in pair[1]])),file=trace)
            if leg is None or "first_command" not in leg: return
            if "wheel_targets" not in leg and not rig.parked:
                targets={k:math.radians(v.Get()) for k,v in rig.drives.items()}
                if any(abs(v)>.01 for v in targets.values()): leg["wheel_targets"]=dict(t=self.now,rad_s=targets)
            if "wheel_feedback" not in leg and "wheel_targets" in leg and self.now>leg["wheel_targets"]["t"]:
                delta={k:float(rig.angles[k])-a for k,a in zip(rig.drives,leg["first_command"]["wheel_rad"])}
                if max(map(abs,delta.values()))>.025: leg["wheel_feedback"]=dict(t=self.now,delta_rad=delta)
        except Exception as exc:
            self.drive_errors[i]="COMMAND_DELIVERY_FAILED"
            raise RuntimeError(self.actor(i)+" 바퀴 명령 전달 실패") from exc

    def record_reservation(self):
        core=self.core
        if self.continuous and core.plan:
            key=(len(core.history),*core.indices)
            if self.ledger_key!=key:
                row=dict(sim_s=self.now,revision=len(core.history),blocks=list(core.indices),
                         actual=self.poses,epoch=core.epoch,states=core.states)
                with (self.m.run/"reservation_ledger.jsonl").open("a") as out:
                    print(json.dumps(row),file=out)
                self.ledger_key=key
            return
        plan=core.plan
        slot=core.slot if plan else None
        version=(core.revision,len(core.history))
        key=(version,slot,tuple(core.temp_holds),tuple(self.m.holds),tuple(self.zones))
        if key==self.ledger_key: return
        record=dict(sim_s=self.now,version=version,slot=slot,
                    previous=self.ledger_key,held=self.m.holds,temporary_holds=core.temp_holds,
                    arm_regions={self.actor(i):np.asarray(region).tolist() for i,region in self.zones.items()},
                    actions=self.actions,actual=self.poses,load=self.m.envelopes.cargo)
        if plan:
            edges=[(path[min(slot,len(path)-1)],path[min(slot+1,len(path)-1)]) for path in plan]
            cells=[[self.m.snap(*p[:2],math.degrees(p[2])) for p in edge] for edge in edges]
            record.update(epoch=core.epoch,edges=edges,cells=cells,geometry_intersects=self.m.envelopes.clash(edges),
                          vertex_conflict=cells[0][1][:2]==cells[1][1][:2],
                          edge_swap=cells[0][0][:2]==cells[1][1][:2] and cells[0][1][:2]==cells[1][0][:2],
                          scheduled_s=[float(core.times[min(slot+k,len(core.times)-1)]) for k in (0,1)])
        with (self.m.run/"reservation_ledger.jsonl").open("a") as stream:
            print(json.dumps(record,ensure_ascii=False),file=stream)
        self.ledger_key=key

    def observe_waits(self,agents):
        for i,agent in enumerate(agents.values()):
            state=agent["state"]
            waiting=state.startswith("WAIT") or state in ("PLAN_BLOCKED","OBSTACLE_STOP","COMPUTING_CBS")
            plan=self.core.plan
            slot=self.core.slot if plan else None
            version=(self.core.revision,len(self.core.history)) if i<2 else None
            signature=(state,agent["action"],agent["reservation_owner"],slot,version,agent["section"])
            old=self.wait_evidence.get(i)
            if old and (not waiting or signature!=old[0] or self.phase!="ACTIVE"):
                record=old[1]
                record.update(end_s=self.now,duration_s=self.now-record["start_s"],end_poses=self.poses)
                with (self.m.run/"wait_evidence.jsonl").open("a") as stream:
                    print(json.dumps(record,ensure_ascii=False),file=stream)
                del self.wait_evidence[i]
            if not waiting or i in self.wait_evidence or self.phase!="ACTIVE": continue
            record=dict(robot=self.actor(i),kind=state,start_s=self.now,owner=agent["reservation_owner"],
                        plan_version=version,action=self.actions.copy(),poses=self.poses,
                        resume=agent["wait_until"],section=agent["section"],slot=slot,
                        geometry=agent["reservation_evidence"],epoch=self.core.epoch if plan else None)
            if i<2 and plan:
                pair=[]
                for k,path in enumerate(plan):
                    j=min(slot,len(path)-1)
                    # Show the next requested move if this client is on an explicit WAIT.
                    if k==i:
                        while j+1<len(path)-1 and path[j]==path[j+1]: j+=1
                        if j==slot and path[j]!=path[min(j+1,len(path)-1)] and self.core.settled_pose(i) is not None:
                            j=min(j+1,len(path)-1)
                    pair.append((path[j],path[min(j+1,len(path)-1)]))
                evidence=agent["reservation_evidence"] or {}
                if evidence.get("conflict_edges_map"): pair=evidence["conflict_edges_map"]
                hit=self.m.envelopes.clash(pair,tracking=evidence.get("clearance_extra_m",0.))
                record.update(edges=pair,cells=[[self.m.snap(*p[:2],math.degrees(p[2])) for p in edge] for edge in pair],
                              schedule_s=[float(self.core.times[min(slot+k,len(self.core.times)-1)]) for k in (0,1)],
                              intersect=hit,body_sections=[[(lo.tolist(),hi.tolist()) for lo,hi in
                                  self.m.envelopes.sections(k,tuple(a),tuple(b),self.m.envelopes.cargo[k])] for k,(a,b) in enumerate(pair)])
                if hit and record["owner"] is None and state=="WAIT_RESERVATION": record["owner"]=self.actor(1-i)
            self.wait_evidence[i]=(signature,record)

    def progress_packet(self):
        from progress import agent_state
        agents={}
        for i,label in enumerate(("agent_husky","agent_jackal","agent_ur5e")):
            fault=self.worker_faults.get(self.actor(i))
            ctrl=self.core.states[i] if i<2 else ""
            leg=self.active_legs.get(i)
            if leg and ctrl=="WAITING" and self.core.plan:
                v,w=getattr(self,"last_cmd",ZERO)[i]
                if abs(v)>.005 or abs(w)>.01: ctrl="DOCK_ALIGN"
            thinking=any(a.tcp in self.ik_pending for a in self.arms[i])
            state,brief=agent_state(self.actions[i],ctrl,leg is not None,fault,thinking)
            if i in self.drive_errors: state,brief=self.drive_errors[i],"바퀴 명령 전달 실패"
            elif i in self.drive_health: state,brief=self.drive_health[i],"구동 명령 대비 실제 운동 정체"
            elif ctrl=="DRIVE_STALLED" and leg and leg.get("wheel_targets") and not leg.get("wheel_feedback"):
                state,brief="DRIVE_FAULT","바퀴 목표 수신 후 구동 피드백 없음"
            if state=="RUNNING" and leg:
                brief=leg["dock"]+" 이동 중"
            elif state in ("RUNNING","COMPUTING_IK") and i==2:
                brief="table1 물체 분류 중"
            if fault: brief=f"{self.failed_work.get(i,'작업')} · {brief} · {fault[:72]} · 안전 정지"
            elif self.phase in ("FAILED","CANCELLED") and state!="DONE": brief+=" · 시험 정지"
            release={"WAIT_BOX_READY":"담당 박스 세 물체 해제·안정 및 UR5e 후퇴",
                     "WAIT_WORKSPACE":"겹치는 팔 작업 영역 해제","WAIT_OBJECT":"table1 미분류 물체 해제",
                     "WAIT_RESERVATION":"현재 경로의 공동 예약 개방","PLAN_BLOCKED":"현재 형상에서 유효한 공동 경로 확보"}
            available=[n for n in CFG["initial"] if self.location[n]==("table2" if i==0 else "table3")
                       and self.owner[n] is None] if i<2 else [
                           n for n in CFG["initial"] if self.location[n] in ("table1","handoff") and self.owner[n] is None]
            if i<2:
                available.extend(b for b in self.ready if self.assigned.get(b)==self.actor(i)
                                 and self.location[b]=="table1" and self.owner[b] is None)
            last_done=next((e for e in reversed(self.events) if e[1]==self.actor(i) and
                            e[2].startswith(("LIFTED ","RELEASED ","READY_FOR_TRANSPORT ","DONE"))),None)
            if self.continuous and leg and self.core.blocks:
                k=self.core.indices[i]
                sequence=self.core.blocks[i]
                if self.core.plan is None:
                    brief=f"{leg['dock']} 경로·예약 계산 중"
                else:
                    brief=f"{leg['dock']} · {k}/{len(sequence)}구간 · {ctrl}"
            why=release.get(state)
            owner=section=None
            elapsed=None
            evidence=None
            if leg and i in self.core.resource_wait:
                since,why=self.core.resource_wait[i]
                elapsed=max(0.,self.now-since)
                evidence=self.core.wait_geometry.get(i,{})
                owner=evidence.get("peer")
                section=f'{leg["dock"]} {evidence.get("start","")} → {evidence.get("goal","")}'
                if evidence.get("kind")=="arm_sweep":
                    section=f'구간 {evidence["slot"]} map XY {evidence["bounds_map"]}'
                if evidence.get("kind")=="independent_no_route":
                    state,brief="PLAN_BLOCKED","단독 경로 확보 대기"
            elif state=="WAIT_RESERVATION" and leg:
                section=leg["dock"]+" 구간 "+str(self.core.slot)
                if self.core.plan:
                    j=self.core.slot
                    edges=[[path[min(j+k,len(path)-1)] for k in (0,1)] for path in self.core.plan]
                    evidence=dict(edges_map=edges,slot=j,scheduled_until_s=float(self.core.times[min(j+1,len(self.core.times)-1)]))
                    section=f'{leg["dock"]} 구간 {j} {self.m.snap(*edges[i][1][:2],math.degrees(edges[i][1][2]))}'
                why="예약 간선의 실측 통과 확인"
                block=self.core.advance_blocks.get(i)
                if block and self.core.plan and (block["epoch"],block["slot"])==(self.core.epoch,self.core.slot):
                    evidence=block
                    owner=block["peer"]
                    section=f'구간 {block["blocked_slot"]}, 셀 {block["cells"][1-i]}, 시각 {block["blocked_interval_s"]}'
                    why="해당 간선의 실측 해제 또는 공동 시간표 재검증"
            if state=="PLAN_BLOCKED" and i in self.core.wait_geometry:
                evidence=self.core.wait_geometry[i]
                owner=evidence.get("peer")
                section=f'{evidence.get("start")} → {evidence.get("goal")}'
            if state=="WAIT_WORKSPACE":
                owner,section=self.zone_waits.get(i,(None,self.actions[i]))
                why="겹치는 팔 작업 공간 해제"
            if state=="WAIT_STACK":
                section=self.zone_waits.get(i,(None,None))[1]
                why="받침 물체가 지정 박스에 안착하고 해제"
            if state=="WAIT_SLOT":
                section=str(self.relay_slots)
                why="UR5e가 점유 물체를 들어 슬롯을 비움"
            if why:
                key=(state,owner,section)
                if evidence and "blocked_slot" in evidence:
                    key=(state,owner,evidence.get("epoch"),evidence["blocked_slot"],str(evidence.get("cells")))
                if self.wait_views.get(i,(None,))[0]!=key: self.wait_views[i]=(key,self.now)
                if elapsed is None: elapsed=self.now-self.wait_views[i][1]
                brief+=f" · {owner+' ' if owner else ''}{section+' ' if section and not section.startswith('WAIT') else ''}{int(elapsed)//5*5}초 · {why}"
            else: self.wait_views.pop(i,None)
            if self.phase=="FAILED" and self.trial=="all":
                if fault: brief=f"{self.failed_work.get(i,self.actions[i])} · 실패 · {fault}"
                else: brief=f"{self.actions[i]} · 전체 시험 정지"
                state="FAILED" if fault else "STOPPED"
            agents[label]=dict(robot=self.actor(i),state=state,activity=brief,action=self.actions[i],
                               reservation_owner=owner,section=section,elapsed_s=elapsed,wait_start_s=self.now-elapsed if elapsed is not None else None,
                               reservation_evidence=evidence,failure=fault,
                               goal=leg["dock"] if leg else None,follower=ctrl,ready_objects=available,
                               wait_until=why,last_completion=last_done,
                               last_event=next((e for e in reversed(self.events) if e[1]==self.actor(i)),None))
        husky=agents["agent_husky"]
        husky.update(table2_targets=self.table2_targets,handed_over=[n for n in self.table2_targets if n in self.raw_handoffs])
        husky["activity"]+=f" · table2 대상 {self.table2_targets} · 인계 {husky['handed_over']}"
        jackal=agents["agent_jackal"]
        received=[n for n,row in self.raw_handoffs.items() if row["actor"]==self.actor(1)]
        jackal.update(handed_over=received,paired_handoff=self.paired_handoff)
        jackal["activity"]+=f" · 양팔 인계 {received}"
        sorted_names=[n for n in CFG["initial"] if self.location[n] in CFG["cartons"] and self.owner[n] is None]
        agents["agent_ur5e"].update(classified=sorted_names)
        agents["agent_ur5e"]["activity"]+=f" · 분류 {len(sorted_names)}/{len(CFG['initial'])}"
        for label in ("agent_husky","agent_jackal"):
            row=agents[label]
            if wait:=self.box_waits.get(row["robot"]):
                row["box_wait"]=wait.copy()
                if wait["end_s"] is None:
                    row["activity"]+=" · 대기 진입 (x,y,yaw) "+str([round(v,3) for v in wait["entry"]])
        if self.wall_wait:
            for i,stats in self.wall_wait.report()["agents"].items():
                agent=list(agents.values())[int(i)]
                agent["wall_wait"]=stats
                agent["activity"]+=(f" · 실시간 대기 {stats['current_s']:.1f}초 / 최대 {stats['max_s']:.1f}초"
                                    f" / 누적 {stats['total_s']:.1f}초")
        return agents

    def record(self):
        objs={}
        for n,p in starts().items():
            pose=self.pose("/Packing/"+n) if n in self.owner and n!="parts" else matrix(p,Rotation.from_euler("z",yaw_degrees(n),degrees=True))
            objs[n]=dict(xyz=pose[:3,3].tolist(),quat=Rotation.from_matrix(pose[:3,:3]).as_quat().tolist(),
                         owner=self.owner.get(n),location=self.location.get(n))
        agents=self.progress_packet()
        if self.phase in ("DONE","FAILED","CANCELLED","PROBE_DONE"):
            if self.wall_wait:
                self.wall_wait.observe(self,agents,terminal=True)
                agents=self.progress_packet()
            self.observe_waits(agents)
        if self.phase=="ACTIVE":
            placed={n:body for n,body in objs.items() if body["location"] in CFG["cartons"]}
            if placed:
                contacts=sorted({(n,path) for (n,path),t in self.recent.items() if n in placed and self.now-t<.75})
                with (self.m.run/"packed_object_trace.jsonl").open("a") as trace:
                    print(json.dumps(dict(t=self.now,objects=placed,contacts=contacts,actions=self.actions)),file=trace)
        display_paths=None
        if self.jackal_forecast is not None:
            display_paths=list(self.core.display_paths)
            if not display_paths[1]: display_paths[1]=self.jackal_forecast
        from map_release import atomic as publish_status
        publish_status(self.m.run/"packing.json",dict(display_paths=display_paths,version=self.m.version,run_id=self.m.run.name,agents=agents,wall_wait=self.wall_wait.report() if self.wall_wait else None,
               grid_motion="swept_cardinal_corridor" if self.continuous else "arm_leading_cardinal" if self.m.envelopes.cell_grid else None,
               navigation_only=self.navigation_result() if self.trial in NAVIGATION_TRIALS else None,
               table3_departure=self.table3_departure,
               execution_mode="probe" if self.verification_probe else "scene",time=self.now,active_at=self.active_at,state_seconds=self.state_seconds,phase=self.phase,error=self.detail,
               direct_slot_occupants=list(self.direct_slots.values()),relay_slots=self.relay_slots,raw_deliveries=self.deliveries,raw_handoffs=self.raw_handoffs,panda_handoff_stop=self.handoff_stop,paired_handoff=self.paired_handoff,table2_targets=self.table2_targets,box_waits=self.box_waits,actions=self.actions,events=self.events,objects=objs,ur=self.ur.read(),locks=self.locks,
               holds=self.m.holds,radii=self.m.radii,cargo_bounds=self.m.envelopes.cargo,
               policy=self.policy,assignments=self.assigned,handoffs=self.handoffs,loads=self.confirmed_loads,worker_faults=self.worker_faults,
               observed=[list(map(int,v)) for v in self.m.dynamic],
               packing_complete=self.packed,pick_attempts=self.pick_attempts,grasp_mode="sim_pose_contact_assist",
               assets=str(ASSETS),unsafe_contacts=sorted(self.unsafe),contact_at=self.contact_at,cbs=self.core.states,plans=self.core.history,active_paths=self.core.plan,
               wait_s=self.core.wait_seconds,cbs_waits=self.core.wait_intervals,wait_edges=self.core.wait_edges,retained_search_wall_s=self.core.retained_search_wall_s,resource_waits=self.timing,
               pending_waits=self.wait_start,replans=self.core.replans,planning_events=self.core.events,active_constraints=self.attachments,legs=self.legs,
               reservation_slot=self.core.slot if self.phase=="ACTIVE" and self.core.plan else None,
               reservation_epoch=self.core.epoch if self.phase=="ACTIVE" and self.core.plan else None,
               workspace=[None if w is None else np.asarray(w).tolist() for w in self.m.envelopes.workspace],
               grasp_offsets={n:[mat.tolist() for mat in self.offset[n]] for n in self.attachments},
               base_poses=self.poses,arm_positions=[rig.arm.read() for rig in self.rigs],
               loaded_parallel_motion=self.loaded_motion,drive_samples=list(self.drive_samples),box_ready_at=self.ready,jackal_departed_s=self.jackal_departed,
               timings=dict(ik_wall_s=self.ik_wall,control_wall_s=self.control_wall[-900:],scan_age_s=self.scan_age[-900:],
                            cbs=self.core.plan_timings,control_period_wall_s=self.control_period[-900:],
                            arm_motion=self.arm_motion,box_events=self.event_latency),reverse_segments=self.reverse_runs,
               direct_delivery_s=self.direct_delivery_time,transported=sorted(self.transported),
               packing_fixtures=self.contents_joints,table_fixtures=self.nests,actual=[list(v) for v in self.trajectory],
               min_center_m=self.minimum))
    def navigation_result(self):
        completed=[leg["robot"] for leg in self.legs if leg.get("measured_dock") and
                   leg.get("wheel_feedback") and leg.get("first_motion_s") is not None and
                   (self.trial not in ("grid-step","grid-husky-drive") or leg.get("grid_step_feedback",{}).get("verified"))]
        measured_legs=len(completed)
        completed=list(dict.fromkeys(completed))
        prefix_name=None
        if self.trial in ("grid-retreat","grid-turn-straight"):
            key,prefix_name=(("retreat_prefix","table3_initial_retreat") if self.trial=="grid-retreat"
                             else ("turn_straight_prefix","table3_turn_straight"))
            completed=[leg["robot"] for leg in self.legs if leg.get(key,{}).get("verified")]
        return dict(trial=self.trial,requested=self.nav_requested,
                    verified_prefix=prefix_name if completed else None,
                    completed=completed,blocked=[name for name,row in self.nav_check.items() if not row["reachable_goal"]],
                    measured_legs=measured_legs,both_docks_reached=self.trial=="grid-route" and len(completed)==2,
                    both_steps_completed=self.trial=="grid-step" and len(completed)==2,arm_targets_held=self.nav_joint_targets is not None,
                    authorizations_saved=self.nav_plan_count)

    def record_navigation_grant(self):
        if not self.core.plan or self.nav_plan_count==len(self.core.history): return
        # Persist each joint booking before either wheel controller receives its first command.
        with (self.m.run/"navigation_grants.jsonl").open("a") as stream:
            for index in range(self.nav_plan_count,len(self.core.history)):
                print(json.dumps(dict(sim_s=self.now,index=index,plan=self.core.history[index])),file=stream)
        self.nav_plan_count=len(self.core.history)

    def run(self,app,sim,args):
        self.verification_probe=args.probe
        from robotiq import MOTOR,angle
        self.ur=ArmRig(self.ur_base,dict(rest={**UR_HOME,MOTOR:angle(.038)},initial_joints=self.m.ready_joints[2]))
        from live_state import LiveState
        self.presentation=LiveState(self)
        self.arms=[[Arm(self,0)],[Arm(self,1,"left"),Arm(self,1,"right")],[Arm(self,2)]]
        step=0
        workers={}
        last_progress=0.
        last_key=None
        scopes=self.trial
        if scopes not in ("grid-drive",*NAVIGATION_TRIALS,"roundtrip","all","sort","tape-stack","dock","layout","dispatch","handle_box1","handle_box2") and not scopes.startswith("load-"): raise ValueError(scopes)
        try:
            while app.is_running() and not (self.m.run/"end_requested.json").exists():
                wall=time.monotonic()
                sim.step()
                step+=1
                self.now=float(sim.get_simulation_time())
                self.poses=[r.state(False) for r in self.rigs]
                if step<=101 or step%3==0:
                    with (self.m.run/"ur_measured.jsonl").open("a") as out:
                        print(json.dumps(dict(t=self.now,wall_ns=time.time_ns(),action=self.actions[2],
                                        q=self.ur.read(),goal=self.ur.target),separators=(",",":")),file=out)
                if self.handoff_stop and "lifted_s" not in self.handoff_stop:
                    record=self.handoff_stop
                    record["parked_samples"]=record.get("parked_samples",0)+1
                    if any(self.last_cmd[0]): raise ValueError("인계 후 박스 파지 중 Husky 주행 명령")
                    drift=math.dist(self.handoff_hold[:2],self.poses[0][:2])
                    turn=abs(math.remainder(self.handoff_hold[2]-self.poses[0][2],2*math.pi))
                    record["max_translation_m"]=max(record["max_translation_m"],drift)
                    record["max_yaw_rad"]=max(record["max_yaw_rad"],turn)
                    if 0 not in self.m.holds: raise ValueError("마지막 인계 후 Husky 정지 예약 해제")
                    if drift>.01 or turn>.035:
                        from feedback_guard import held_excursion
                        held_excursion(self,0,record,drift,turn)
                    else: record.pop("excursion_started_s",None)
                if scopes=="grid-turn-straight" and self.phase=="ACTIVE":
                    from navigation_checkpoint import sample_reserved_pose
                    sample_reserved_pose(self,step)
                self.minimum=min(self.minimum,math.dist(self.poses[0][:2],self.poses[1][:2]))
                if step%4==0:
                    for i,rig in enumerate(self.rigs):
                        carried={n for n,v in self.owner.items() if v==self.actor(i)}
                        rig.carried=carried|{n for n,v in self.location.items() if v in carried}
                    for i,rig in enumerate(self.rigs): rig.peer_carried=self.rigs[1-i].carried
                    self.scans=[r.scan() for r in self.rigs]
                    nav_scans=[r.obstacle_scan if s is not None else None for r,s in zip(self.rigs,self.scans)]
                    self.m.raycast_owners_known=True
                if step%(4 if self.m.envelopes.cell_grid else 24)==0:
                    for q,p in zip(self.trajectory,self.poses):
                        moved=not q or math.dist(q[-1][:2],p[:2])>(self.m.grid/8 if self.m.envelopes.cell_grid else .02)
                        turned=self.m.envelopes.cell_grid and q and abs(math.remainder(p[2]-q[-1][2],2*math.pi))>.05
                        if moved or turned: q.append(p)
                if (step==48 and EXACT and self.continuous and self.core.live_jobs and
                        self.phase=="READY" and self.trial=="all"):
                    from initial_forecast import prepare
                    self.jackal_forecast=prepare(self)
                if step>=100 and step%2==0:
                    self.presentation.update_screen(self,step)
                if self.toolbar is not None and step%2==0:
                    from isaacsim.core.rendering_manager import RenderingManager
                    self.toolbar.physics(self.now,self.location)
                    RenderingManager.render()
                    app.update()
                if step==60:
                    atomic(self.m.run/"simulation.json",dict(version=self.m.version,scenario="packing",robots=[r.root for r in self.rigs],scene=str(self.m.scene)))
                    self.record()
                if self.phase=="READY" and step>=100:
                    self.phase="ACTIVE"
                    self.active_at=self.now
                    self.m.holds=dict(enumerate(self.poses))
                    mount=self.pose(self.ur_base)[:3,3]
                    if np.linalg.norm(mount-CFG["ur_base"])>.002:
                        raise ValueError("UR5e 고정판과 실제 관절 베이스 불일치 "+str(mount))
                    atomic(self.m.run/"initial_state.json", dict(time=self.now, frame="map",version=self.m.version,
                        ur_mount=dict(measured_xyz=mount.tolist(),expected_xyz=CFG["ur_base"]),
                        robots={self.actor(i):dict(dock=self.m.jobs[self.actor(i)]["start_dock"],
                            commanded=self.m.starts[i],measured_xyz=list(map(float,r.pos)),
                            yaw_deg=math.degrees(self.poses[i][2]),grid=self.m.snap(*self.poses[i][:2],math.degrees(self.poses[i][2])),
                            stopped=self.stopped(i),joints=r.arm.read()) for i,r in enumerate(self.rigs)},
                        tcp_map={a.tcp:a.tcp_world()[:3,3].tolist() for group in self.arms for a in group},
                        locations=self.location,owners=self.owner,ur_joints={n:v for n,v in self.ur.read().items() if n in UR_HOME},
                        robotiq_joints={n:v for n,v in self.ur.read().items() if n not in UR_HOME},
                        object_poses={n:self.pose("/Packing/"+n).tolist() for n in self.owner if n!="parts"}))
                    if self.continuous and scopes=="all":
                        for i in range(2): self.measure_travel_shape(i,None,False)
                    from initial import check
                    from pathlib import Path
                    baseline=Path(os.environ["PACKING_REPLAY_INITIAL"])
                    check(json.loads((self.m.run/"initial_state.json").read_text()),json.loads(baseline.read_text()))
                    if scopes in ("all","dock","roundtrip"):
                        self.table2_targets=shuttle_items(self.policy)
                        observed=set()
                        center=np.asarray(CFG["tables"]["table2"])
                        yaw=Rotation.from_euler("z",CFG["table_yaw_deg"],degrees=True).inv()
                        length,width,top=table_size("table2")
                        for name in CFG["initial"]:
                            point=self.pose("/Packing/"+name)[:3,3]
                            local=yaw.apply([*(point[:2]-center),0])
                            if abs(local[0])<length/2 and abs(local[1])<width/2 and abs(point[2]-top)<.012:
                                observed.add(name)
                        if observed!=set(self.table2_targets):
                            raise ValueError(f"table2 실측 배치 {observed} / 예정 {self.table2_targets}")
                    workers={i:self.mobile(i) for i in (0,1) if scopes in ("all","dock")}
                    if scopes in NAVIGATION_TRIALS:
                        if not self.m.envelopes.cell_grid: raise ValueError("주행 시험에 점유지도 격자가 필요합니다")
                        self.nav_joint_targets=[dict(rig.target) for rig in (self.rigs[0].arm,self.rigs[1].arm,self.ur)]
                        if scopes=="grid-husky-drive":
                            self.m.navigation_step_edges={}
                            workers={0:self.husky_drive_check()}
                        elif scopes=="grid-husky-retreat":
                            self.m.navigation_step_edges={}
                            workers={0:self.travel(0,"husky_table1")}
                        elif scopes=="grid-step":
                            self.m.navigation_step_edges={}
                            workers={i:self.travel(i,"grid_step",grid_step=True) for i in (0,1)}
                        else:
                            from swept_execution import DOCK_SEQUENCE
                            goals=[seq[0] for seq in DOCK_SEQUENCE] if self.continuous else ["husky_table1","jackal_direct"]
                            self.nav_requested=dict(zip((self.actor(0),self.actor(1)),goals))
                            workers={i:self.travel(i,dock) for i,dock in enumerate(goals)}
                    if scopes=="grid-drive": workers={1:self.grid_drive_trial()}
                    if scopes=="roundtrip": workers={0:self.roundtrip_trial()}
                    if scopes=="dispatch": workers={i:self.ship(i) for i in (0,1)}
                    if scopes in ("sort","dispatch","all","tape-stack"): workers[2]=self.sorting()
                    if scopes.startswith("load-"):
                        _,carrier,box=scopes.split("-")
                        i=int(carrier=="jackal")
                        self.rigs[1-i].park(True)
                        workers[i]=self.loaded_carton_trial(i,box)
                    if scopes in ("handle_box1","handle_box2"):
                        workers[1]=self.empty_handle(scopes.removeprefix("handle_"))
                    from wall_wait import WorkMonitor
                    self.wall_wait=WorkMonitor(self.m.run,workers,self.now)
                    last_progress=self.now
                cmd=ZERO
                if self.phase=="ACTIVE" and step%4==0: self.check_passage()
                if self.phase=="ACTIVE" and step%4==0:
                    packet=self.progress_packet()
                    self.wall_wait.observe(self,packet)
                    sim_elapsed=self.now-self.active_at
                    if sim_elapsed>.5:
                        self.m.wall_per_sim=(time.monotonic()-self.wall_wait.begin)/sim_elapsed
                if self.phase=="ACTIVE" and step%12==0:
                    packet=self.progress_packet()
                    self.observe_waits(packet)
                    self.record_reservation()
                    joints=[]
                    for group in self.arms:
                        measured=group[0].rig.read()
                        joints.append([float(measured[n]) for a in group for n in a.chain.names])
                    with (self.m.run/"agent_trace.jsonl").open("a") as trace:
                        trace.write(json.dumps(dict(t=self.now,wall_s=time.monotonic()-self.wall_wait.begin,joints=joints,base=self.poses,
                            state=[a["state"] for a in packet.values()],wait=[a["wait_until"] for a in packet.values()],
                            action=self.actions),ensure_ascii=False)+"\n")
                if self.phase=="ACTIVE":
                    if self.unsafe: raise ValueError("기구 충돌 "+str(sorted(self.unsafe)[:3]))
                    if self.nav_joint_targets is not None and self.nav_joint_targets!=[
                            rig.target for rig in (self.rigs[0].arm,self.rigs[1].arm,self.ur)]:
                        raise ValueError("주행 단독 시험 중 팔·그리퍼 명령 변경")
                    for name in self.attachments:
                        i=("husky_panda","jackal_piper","ur5e").index(self.owner[name])
                        arms=self.arm_for[name]
                        obj=self.pose("/Packing/"+name)
                        if any(np.linalg.norm((obj@offset)[:3,3]-a.tcp_world()[:3,3])>.049 for a,offset in zip(arms,self.offset[name])):
                            raise ValueError(name+" 운반 중 파지 이탈")
                    for i,w in list(workers.items()):
                        try: next(w)
                        except StopIteration: del workers[i]
                        except Exception as exc:
                            if scopes=="all":
                                self.failed_work[i]=self.actions[i]
                                self.worker_faults[self.actor(i)]=str(exc)
                                raise RuntimeError(f"{self.actor(i)} · {self.actions[i]} · {exc}") from exc
                            if not isinstance(exc,ValueError): raise
                            if scopes in NAVIGATION_TRIALS or self.unsafe or (i<2 and i not in self.m.holds):
                                raise
                            # Keep the stopped robot, its load and work area reserved.
                            # Independent workers can finish outside this reservation.
                            rig=self.ur if i==2 else self.rigs[i].arm
                            measured=rig.read()
                            rig.target.update({k:measured[k] for k in rig.target})
                            rig.apply()
                            self.failed_work[i]=self.actions[i]
                            self.worker_faults[self.actor(i)]=str(exc)
                            self.log(i,"FAULT_HOLD "+str(exc))
                            del workers[i]
                            self.revise()
                    if scopes=="sort" and self.actions[2]=="WAIT table1 미분류 물체 해제" and any(row[0]=="table1" for row in CFG["initial"].values()): workers.clear()
                    if scopes=="dock" and {shuttle_items(self.policy)[0],*CFG["handoff"]["jackal_batches"][0]}<=self.lifted: workers.clear()
                    if not workers:
                        if self.worker_faults: raise ValueError(str(self.worker_faults))
                        if scopes=="grid-route" and not self.navigation_result()["both_docks_reached"]:
                            raise ValueError("두 로봇의 지정 도크 도착과 정차를 모두 확인하지 못했습니다")
                        if scopes in NAVIGATION_TRIALS and not self.navigation_result()["completed"]:
                            raise ValueError("고정 시작 자세에서 도착한 주행 목표 없음")
                        if scopes in ("all","dispatch"):
                            if scopes=="all":
                                expected={n:self.actor(0 if table=="table2" else 1) for n,(table,_,_) in CFG["initial"].items() if table in ("table2","table3")}
                                if self.deliveries!=expected or any(self.relay_slots) or self.direct_slots:
                                    raise ValueError("원물체 인계 또는 슬롯 해제 누락")
                            self.check_contents()
                            if set(self.transported)!=set(CFG["cartons"]) or set(self.assigned.values())!={self.actor(0),self.actor(1)}:
                                raise ValueError("두 로봇의 개별 상자 인계 확인 실패")
                            for box in CFG["cartons"]:
                                if self.location[box]!="table3" or self.owner[box] is not None or box in self.attachments:
                                    raise ValueError("미인계 "+box)
                                proof=self.handoffs[box]
                                carrier=0 if proof["carrier"]==self.actor(0) else 1
                                station=("husky_final","jackal_final")[carrier]
                                if not self.at_dock(carrier,station) or not self.stopped(carrier):
                                    raise ValueError(proof["carrier"]+" 인계 도크 최종 정지 미확인")
                                proof["parked_dock"]=list(self.poses[carrier])
                                pose=self.pose("/Packing/"+box)
                                delta=pose[:3,3]-np.asarray(proof["slot"])
                                yaw=CFG["final_slots"][proof["carrier"]]["yaw_deg"]
                                angle=(Rotation.from_euler("z",yaw,degrees=True).inv()*Rotation.from_matrix(pose[:3,:3])).magnitude()
                                if np.linalg.norm(delta[:2])>.023 or abs(delta[2])>.006 or angle>.18:
                                    raise ValueError(box+" 최종 슬롯 지지 자세 변경 "+str(pose[:3,3]))
                                proof.update(final_xyz=pose[:3,3].tolist(),orientation_error_rad=angle,verified_at_s=self.now)
                        self.phase="DONE" if scopes=="all" else "PROBE_DONE"
                    elif step%4==0 and len(self.m.holds)==2:
                        if all(s is not None for s in self.scans):
                            self.core.update_scans(self.now,nav_scans,self.poses)
                        self.last_control_wall=None
                        self.last_sample=None
                    elif step%4==0 and len(self.m.holds)<2:
                        if any(math.dist(self.poses[i][:2],p[:2])>.045 for i,p in self.m.holds.items()):
                            self.revise()
                        tic=time.perf_counter()
                        if self.last_control_wall is not None: self.control_period.append(tic-self.last_control_wall)
                        self.last_control_wall=tic
                        if len(self.control_period)>3600: del self.control_period[:900]
                        self.m.measured_twists=[(r.forward_speed,r.lateral_speed,r.yaw_rate) for r in self.rigs]
                        if self.table3_departure and self.core.plan is None:
                            from departure_execution import advance_cursor
                            advance_cursor(self)
                        self.measure_final_pair()
                        self.last_cmd=self.core.step(self.now,self.poses,nav_scans)
                        if self.continuous or scopes in NAVIGATION_TRIALS: self.record_navigation_grant()
                        if self.table3_departure:
                            from departure_execution import reject_unsettled_pivot
                            self.last_cmd=reject_unsettled_pivot(self,self.last_cmd)
                            if scopes=="grid-retreat":
                                from departure_execution import brake_before_pivot
                                self.last_cmd=brake_before_pivot(self,self.last_cmd)
                            elif scopes=="grid-turn-straight":
                                from navigation_checkpoint import brake_at_next_turn
                                self.last_cmd=brake_at_next_turn(self,self.last_cmd)
                        if not self.continuous: self.last_cmd=self.brake_grid_pivots(self.last_cmd)
                        self.control_wall.append(time.perf_counter()-tic)
                        if step%12==0:
                            if (all(self.owner.get(box) in (self.actor(0),self.actor(1)) for box in CFG["cartons"])
                                and all(abs(r.forward_speed)>.02 and abs(c[0])>.02 for r,c in zip(self.rigs,self.last_cmd))):
                                if self.loaded_motion and self.now-self.loaded_motion[-1][1]<.21:
                                    self.loaded_motion[-1][1]=self.now
                                else:
                                    self.loaded_motion.append([self.now,self.now])
                            self.drive_samples.append(dict(t=round(self.now,3),pose=self.poses,cmd=self.last_cmd,
                                 actual=[(r.forward_speed,r.yaw_rate) for r in self.rigs],
                                 wheels=[r.target for r in self.rigs],
                                 states=self.core.states.copy(),phases=[getattr(f,"phase",None) for f in self.core.followers]))
                            with (self.m.run/"base_trace.jsonl").open("a") as trace:
                                arm=self.arms[0][0]
                                local_tcp=np.linalg.inv(arm.base_pose())@arm.tcp_world()
                                jackal_base=self.pose(self.rigs[1].base)
                                piper_forward={a.tcp:(jackal_base@a.chain.steps[0][0])[:3,0].tolist() for a in self.arms[1]}
                                sample=dict(self.drive_samples[-1],piper_mount_forward=piper_forward,actions=list(self.actions),reservation_epoch=self.core.epoch if self.core.plan else None,
                                            table3_departure_phase=self.table3_departure["phase"] if self.table3_departure else None,
                                            slot=self.core.slot if self.core.plan else None,
                                            plan_revision=len(self.core.history) if self.core.plan else None,
                                            reserved_edges=[[path[min(self.core.slot+k,len(path)-1)] for k in (0,1)]
                                                            for path in self.core.plan] if self.core.plan else None,
                                            panda_joints={n:float(arm.rig.read()[n]) for n in arm.chain.names},
                                            panda_tcp_base=local_tcp.tolist(),docks=[self.active_legs.get(i,{}).get("dock") for i in (0,1)],replans=self.core.replans)
                                if self.continuous:
                                    sample.update(block_indices=self.core.indices.copy(),reserved_edges=self.core.current_edges)
                                if scopes in NAVIGATION_TRIALS or args.probe and self.continuous:
                                    sample["wheel_feedback"]=[{
                                        "axle_gains": r.axle_gains, "lateral_m_s": r.lateral_speed,
                                        "support": r.wheel_support(self.now),
                                        "joint_rad": {n:float(r.angles[n]) for n in r.drives},
                                        "target_rad_s": {n:math.radians(attr.Get()) for n,attr in r.drives.items()}
                                    } for r in self.rigs]
                                trace.write(json.dumps(sample)+"\n")
                        if (scopes in NAVIGATION_TRIALS and self.core.persistent_block is None
                                and self.core.plan is None and self.core.pending is None
                                and self.core.retained is None and self.core.attempted is not None):
                            actor=getattr(self.core,"last_stop_actor",None)
                            if (actor in workers and actor not in self.m.holds
                                    and self.core.states[actor]=="OFF_GRID_REJOIN_BLOCKED" and self.stopped(actor)):
                                pose=self.poses[actor]
                                v,side,w=self.m.measured_twists[actor]
                                # A fresh plan cannot rotate to rejoin an unsnapped heading.
                                # Test the measured stop and its braking allowance so coasting
                                # into a valid start never terminates the trial prematurely.
                                brake=self.m.envelopes.braking_path(actor,pose,math.hypot(v,side),w)
                                coast=sum(math.dist(a[:2],b[:2]) for a,b in zip(brake,brake[1:]))
                                yaw_coast=abs(math.remainder(brake[-1][2]-pose[2],2*math.pi))
                                cell=self.m.snap(*pose[:2],math.degrees(pose[2]))
                                anchor=self.m.grid_pose(cell)
                                yaw_error=abs(math.remainder(pose[2]-anchor[2],2*math.pi))
                                # These are make_plan's standalone connector thresholds. A
                                # 35 mm discrepancy alone only blocks an already-needed connector.
                                # Match the chassis standstill criterion used by transport checkpoints
                                # as well as the measured wheel-speed check above.
                                stationary=math.hypot(v,side)<=.008 and abs(w)<=.015
                                if stationary and (yaw_error>.14+yaw_coast or math.dist(pose[:2],anchor[:2])>.065+coast):
                                    self.core.persistent_block="OFF_GRID_REJOIN_BLOCKED"
                                    self.core.blocked_actor=actor
                        if self.core.persistent_block:
                            fault=self.core.persistent_block
                            index=self.core.blocked_actor
                            if index not in workers: raise ValueError("공동 주행 정지 "+fault)
                            self.core.persistent_block=self.core.last_safety_failure=None
                            self.core.blocked_actor=None
                            del workers[index]
                            leg=self.active_legs.pop(index,None)
                            if leg: leg["failure"]=dict(t=self.now,reason=fault,pose=self.poses[index])
                            self.failed_work[index]=leg["dock"] if leg else self.actions[index]
                            self.worker_faults[self.actor(index)]=fault
                            if scopes=="all":
                                raise RuntimeError(f"{self.actor(index)} · {self.failed_work[index]} · {fault}")
                            self.m.holds[index]=self.poses[index]
                            self.m.goals[index]=self.m.snap(*self.poses[index][:2],math.degrees(self.poses[index][2]))
                            self.rigs[index].park(True)
                            self.log(index,"FAULT_HOLD "+fault)
                            self.revise()
                        self.scan_age.extend(self.now-s[0] for s in self.scans if s is not None)
                        if len(self.control_wall)>3600: del self.control_wall[:900]
                        if len(self.scan_age)>3600: del self.scan_age[:900]
                        if self.last_sample:
                            for j,(a,b) in enumerate(zip(self.last_sample,self.poses)):
                                dist=(b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])
                                if dist<-.0007:
                                    state=self.core.states[j]
                                    reason=("도크 진입 중 차체가 선행해 제동·자세 보정" if state=="DOCK_CLEARANCE_CURVE"
                                        and self.core.plan and self.core.slot+1<len(self.core.plan[j])
                                        and self.core.plan[j][self.core.slot+1][1]<self.core.plan[j][self.core.slot][1] else
                                        "도크에서 회전 여유 확보" if state=="DOCK_CLEARANCE_CURVE" or
                                        self.core.plan and self.core.followers[j].__dict__.get("reverse") else
                                        "스키드 회전축 정렬" if state=="TURNING" else "도킹 위치 피드백 보정")
                                    if self.m.envelopes.cell_grid and self.last_cmd[j][0]<0.:
                                        reason="예약된 도킹 연결 후진" if state=="DOCK_CONNECTOR" else "예약된 격자 직선 후진"
                                    last=next((r for r in reversed(self.reverse_runs) if r["robot"]==self.actor(j)),None)
                                    if not last or self.now-last["end_s"]>.15 or last["reason"]!=reason:
                                        last=dict(robot=self.actor(j),reason=reason,start_s=self.now,start_xy=a[:2],distance_m=0.)
                                        self.reverse_runs.append(last)
                                    last.update(end_s=self.now,end_xy=b[:2],distance_m=last["distance_m"]-dist)
                        self.last_sample=self.poses.copy()
                    cmd=getattr(self,"last_cmd",ZERO) if self.core.plan else ZERO
                    key=(tuple(self.actions),tuple((round(p[0],1),round(p[1],1),round(p[2],1)) for p in self.poses))
                    if key!=last_key: last_key=key; last_progress=self.now
                    if (self.core.pending is not None and not self.core.pending[0].done()):
                        last_progress=self.now
                    if (all(self.actor(i) in self.worker_faults for i in (0,1)) and
                            (2 not in workers or self.actions[2].startswith("WAIT table1"))):
                        raise ValueError(str(self.worker_faults))
                    unavailable=[] if scopes in NAVIGATION_TRIALS else self.unavailable_box_items(workers)
                    if unavailable:
                        raise ValueError(f"작업 중단으로 준비할 수 없는 적재 항목 {unavailable} · {self.worker_faults}")
                    if self.now-last_progress>55:
                        raise ValueError("작업 무진행 "+str(self.worker_faults or self.core.states))
                    if self.now>1500: raise ValueError("작업 시간 한도")
                for i,r in enumerate(self.rigs):
                    if self.m.navigation_grid and self.phase=="READY":
                        r.park(True)
                    if self.phase=="ACTIVE":
                        r.park(i in self.m.holds or i in self.core.temp_holds or not self.core.plan
                               or self.core.settled_pose(i) is not None
                               or (i in self.pivot_brakes and not self.pivot_brakes[i][1]))
                    self.drive(i,r,(0.,0.) if i in self.m.holds or self.phase!="ACTIVE" else cmd[i])
                if self.phase=="ACTIVE":
                    for i,totals in enumerate(self.state_seconds):
                        state=self.core.states[i] if i in self.active_legs else self.actions[i].split(" ",1)[0]
                        totals[state]=totals.get(state,0.)+1/60
                if step%600==0:self.record()
                if self.phase=="DONE":
                    self.presentation.update_screen(self,step,final=True)
                    break
        except Exception as exc:
            self.phase="FAILED"
            self.detail=str(exc)
            import omni.timeline
            omni.timeline.get_timeline_interface().pause()
            if scopes=="all":
                failure=dict(run=self.m.run.name,sim_s=self.now,reason=self.detail,actions=self.actions.copy(),
                             failed_work=self.failed_work,worker_faults=self.worker_faults,poses=self.poses,
                             reservations=len(self.core.history),contacts=sorted(self.unsafe),
                             first_contact_manifolds=self.contact_manifolds,
                             joints=[group[0].rig.read() for group in self.arms],
                             targets=[dict(group[0].rig.target) for group in self.arms])
                self.core.revision+=1
                self.last_cmd=ZERO
                for arm_group in self.arms:
                    rig=arm_group[0].rig
                    measured=rig.read()
                    rig.target.update({k:measured[k] for k in rig.target})
                    rig.apply()
                for r in self.rigs: r.park(True)
                atomic(self.m.run/"first_failure.json",failure)
            for r in self.rigs: r.drive((0.,0.))
            self.record()
            raise
        if self.phase in ("READY","ACTIVE") and (self.m.run/"end_requested.json").exists():
            self.phase="CANCELLED"
            self.detail="실험 종료 요청"
        self.record()
        if args.probe and self.phase=="CANCELLED":
            raise InterruptedError(self.detail)
