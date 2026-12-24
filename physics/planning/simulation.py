"""동일한 창고에서 두 장착 USD, 8개 바퀴, 2개 TiM과 Puck을 물리 계산한다."""
from collections import Counter
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
ROOT=HERE.parent
for folder in ("packing", "transport", "scripts", "jackal_piper"):
    sys.path.insert(0,str(ROOT/folder))
from planner import Mission, NAMES


from types import SimpleNamespace
from runtime import prepare_run, validate_result, report_failure
sys.path.insert(0, str(ROOT.parent))
from desktop import Toolbar, hold_final_view, open_application, visible
args = SimpleNamespace(probe=False, gui=visible())
state_directory = prepare_run()
app = open_application()

def run():
    m=Mission()
    print("복도 지도와 포장 임무를 불러왔습니다.",flush=True)
    import omni.kit.app
    import omni.physx
    import omni.timeline
    import omni.usd
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics
    from isaacsim.core.simulation_manager import SimulationManager as Sim
    manager=omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate("isaacsim.sensors.experimental.physics",True)
    from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor
    sys.path.insert(0,str(ROOT/"jackal_piper"))
    from puck_laser import Puck
    stage=omni.usd.get_context().get_stage()
    stage.GetRootLayer().subLayerPaths.append(str(m.scene))
    UsdGeom.SetStageUpAxis(stage,"Z")
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    if m.run:
        for barrier in ("barrier_B01","barrier_B02"):
            prim=stage.GetPrimAtPath("/World/Corridor/"+barrier)
            if not prim or not prim.HasAPI(UsdPhysics.CollisionAPI) or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                raise ValueError("공개 지도 차단벽 충돌 형상 없음 "+barrier)
        dx,dy,angle=m.release["world_to_map"]
        # Only transform the authored map, before adding the two independent robot prims.
        if not stage.GetPrimAtPath("/World/Corridor"): raise ValueError("지도 Corridor 형상 없음")
        geometry=UsdGeom.Xform.Define(stage,"/World/Corridor")
        if not geometry or geometry.GetOrderedXformOps():
            raise ValueError("공개 지도 Corridor 프레임 및 기존 변환 확인 필요")
        geometry.AddTranslateOp(opSuffix="survey").Set((dx,dy,0.))
        geometry.AddRotateZOp(opSuffix="survey").Set(math.degrees(angle))
    physics=PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/PhysicsScene"))
    physics.CreateEnableGPUDynamicsAttr(False)
    physics.CreateBroadphaseTypeAttr("MBP")
    engine=omni.physx.get_physx_interface()
    query=omni.physx.get_physx_scene_query_interface()
    def transform(path):
        v=engine.get_rigidbody_transformation(path)
        if not v["ret_val"]:
            raise RuntimeError("PhysX body pose unavailable: "+path)
        x,y,z,w=v["rotation"]
        return np.array(v["position"]),Gf.Quatd(w,x,y,z)
    def box(path,xy,size):
        cube=UsdGeom.Cube.Define(stage,path)
        cube.CreateSizeAttr(1.)
        cube.AddTranslateOp().Set((*xy,.45))
        cube.AddScaleOp().Set((*size,.9))
        cube.CreateDisplayColorAttr([(.85,.25,.06)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    for j,(x,y,w,h) in enumerate(m.walls):
        if not m.case.get("packing"):
            box("/TestWall"+str(j),(x,y),(w,h))
    class Rig:
        def __init__(self,i):
            self.i=i
            self.root="/World/"+NAMES[i]
            rig=UsdGeom.Xform.Define(stage,self.root)
            rig.GetPrim().GetReferences().AddReference(str(m.model_dir/NAMES[i]/"robot_assembly.usdc"))
            x,y,h=m.starts[i]
            rig.AddTranslateOp(opSuffix="spawn").Set((x,y,.025-m.models[i]["bounds"][0][2]))
            rig.AddRotateZOp(opSuffix="spawn").Set(h)
            prims=list(Usd.PrimRange(rig.GetPrim()))
            base,=[p for p in prims if p.GetName()=="base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI)]
            self.base=str(base.GetPath())
            PhysxSchema.PhysxArticulationAPI.Apply(base).CreateSleepThresholdAttr(0.)
            for p in prims:
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)
            self.drives={p.GetName():UsdPhysics.DriveAPI.Get(p,"angular").GetTargetVelocityAttr() for p in prims
                         if p.GetName() in m.geometry[i]["wheel_joints"] and p.IsA(UsdPhysics.RevoluteJoint)}
            self.children={p.GetName():str(UsdPhysics.Joint(p).GetBody1Rel().GetTargets()[0]) for p in prims
                           if p.GetName() in m.geometry[i]["wheel_joints"] and p.IsA(UsdPhysics.RevoluteJoint)}
            assert set(self.drives)==set(m.geometry[i]["wheel_joints"])
            self.wheel_position_drives={p.GetName():UsdPhysics.DriveAPI.Get(p,"angular") for p in prims if p.GetName() in self.drives}
            self.parked=False
            self.brake_pose=None
            self.brake_angles={}
            self.angles=dict.fromkeys(self.drives,0.)
            self.ground_impulse=dict.fromkeys(self.drives,0.)
            self.ground_points=dict.fromkeys(self.drives,0)
            self.support_sample_s=None
            self.arm=None
            if m.articulated:
                PhysxSchema.PhysxArticulationAPI.Apply(base).CreateEnabledSelfCollisionsAttr(True)
                for prim in prims:
                    val=m.models[i].get("initial_joints",m.models[i]["rest"]).get(prim.GetName())
                    if val is not None and prim.IsA(UsdPhysics.Joint):
                        linear=prim.IsA(UsdPhysics.PrismaticJoint)
                        axis="linear" if linear else "angular"
                        position=val if linear else math.degrees(val)
                        PhysxSchema.JointStateAPI.Apply(prim,axis).CreatePositionAttr(position)
                        if m.case.get("packing"):
                            UsdPhysics.DriveAPI.Apply(prim,axis).CreateTargetPositionAttr(position)
            self.prev={}
            self.target=None
            self.last_yaw=None
            self.yaw_rate=0.
            self.yaw_integral=0.
            self.axle_balance=0.
            self.pivot_trim=0.
            self.axle_gains=(1.,1.)
            self.axle_trim=(0.,0.)
            self.rear_slip=0.
            self.piper_leading=False
            self.speed_integral=0.
            self.forward_speed=0.
            self.lateral_speed=0.
            self.last_xy=None
            spec=m.specs[i]["scan"]
            angles=np.deg2rad(np.linspace(-spec["fov_deg"]/2,spec["fov_deg"]/2,spec["intervals"]+1))
            tf=np.array(m.models[i]["laser"])
            self.dirs=np.c_[np.cos(angles),np.sin(angles),np.zeros_like(angles)] @ tf[:3,:3].T
            self.mask=None
            self.sensor=RaycastSensor(Raycast.create(self.base+"/TiM571",
                ray_origins=np.tile(tf[:3,3],(len(angles),1)),ray_directions=self.dirs,
                min_range=spec["min_m"],max_range=spec["max_m"],report_hit_prim_paths=True))
            self.puck=Puck(self.base,m.models[i],m.specs[i]["puck"],self.root) if "puck" in m.models[i] else None

        def wheel_support(self,now):
            """Sample wheel heights and integrated ground normal impulses since the last trace."""
            interval=now-self.support_sample_s if self.support_sample_s is not None else None
            self.support_sample_s=now
            info=dict(window_s=interval,base_z_m=float(self.pos[2]),wheels={},
                      axle_trim_m_s=self.axle_trim,rear_slip_m_s=self.rear_slip)
            wheel_rates=self.arm.view.get_dof_velocities().numpy()[0]
            joint_loads=self.arm.view.get_dof_projected_joint_forces().numpy()[0]
            for joint,body in self.children.items():
                xyz,_=transform(body)
                impulse=self.ground_impulse[joint]
                dof=self.arm.names.index(joint)
                info["wheels"][joint]=dict(center_z_m=float(xyz[2]),ground_points=self.ground_points[joint],
                                           ground_impulse_Ns=impulse,mean_normal_N=impulse/interval if interval else None,
                                           rate_rad_s=float(wheel_rates[dof]),projected_joint_Nm=float(joint_loads[dof]),
                                           drive_limit_Nm=self.arm.max_force[joint])
                self.ground_points[joint]=0
                self.ground_impulse[joint]=0.
            return info

        def park(self,enabled):
            # Engage wheel servo brakes at the measured axle angles while the arms share a carton.
            if enabled==self.parked: return
            measured=self.arm.read() if enabled else {}
            self.brake_angles={joint:measured[joint] for joint in self.drives} if enabled else {}
            self.brake_pose=(float(self.pos[0]),float(self.pos[1]),self.last_yaw) if enabled and self.last_yaw is not None else None
            for joint,drive in self.wheel_position_drives.items():
                if enabled:
                    drive.GetTargetPositionAttr().Set(math.degrees(measured[joint]))
                    drive.GetTargetVelocityAttr().Set(0.)
                drive.GetStiffnessAttr().Set(8. if enabled else 0.)
            self.target=None
            self.speed_integral=self.yaw_integral=0.
            self.parked=enabled

        def hold_dock(self):
            """Compensate measured chassis drift while the stopped arm extends and retracts."""
            if not self.parked or self.brake_pose is None: return
            x,y,heading=self.brake_pose
            current=self.last_yaw
            ahead=(x-self.pos[0])*math.cos(current)+(y-self.pos[1])*math.sin(current)
            angle=math.remainder(heading-current,2*math.pi)
            profile=m.geometry[self.i]
            # Reuse the wheel-radius and track calibration for differential odometry.
            # The original position spring remains engaged at the captured wheel phase.
            for joint,drive in self.wheel_position_drives.items():
                side=-1 if "left" in joint else 1
                correction=(ahead+side*angle*profile["track_m"]/2)/profile["wheel_radius_m"]
                measured=self.angles[joint]
                anchored=measured+math.remainder(self.brake_angles[joint]-measured,2*math.pi)
                drive.GetTargetPositionAttr().Set(math.degrees(anchored+correction))

        def drive(self,cmd,pivot_center=None):
            v,w=cmd
            desired_v=v
            direction=-1. if desired_v<0. else 1.
            d=m.geometry[self.i]
            # The archived moving sweep may command zero linear speed while
            # correcting yaw. Keep closed-loop wheel braking active there.
            moving_turn=(bool(m.case.get("packing") and getattr(m,"reference_run",None)) and
                         pivot_center is None and not self.parked and abs(w)>.02)
            # Around a dock the heading loop commands about 0.2 rad/s at 3° error.
            # Include that band in skid-friction compensation on both loaded bases.
            if m.case.get("packing") and not self.parked:
                error=v-self.forward_speed
                bound=d["linear_limit_m_s"]
                if m.envelopes.forward and desired_v==0. and not moving_turn:
                    # Opposed wheel targets on a pivot. Rectifying a noisy speed PID at zero
                    # previously advanced the loaded Jackal during a booked axle rotation.
                    self.speed_integral=0.
                    v=0.
                else:
                    self.speed_integral=float(np.clip(self.speed_integral+1.2*error/60.,-bound,bound))
                    v=float(np.clip(v+1.1*error+self.speed_integral,-bound,bound))
            if abs(w)>.01 and (abs(v)>.07 or m.case.get("packing")):
                # Close the wheel-speed loop on measured chassis yaw. The loaded
                # packing robots need it at low speed as well, to overcome tire scrub.
                desired=.86*w
                error=desired-self.yaw_rate
                bound=3*d["angular_limit_rad_s"]
                if m.case.get("packing") and m.envelopes.cell_grid and desired_v:
                    # On a steering reversal discard the old torque. On an
                    # active turn allow the signed integral to overcome stiction
                    # even when the requested yaw rate is small.
                    if self.yaw_integral*desired<0.: self.yaw_integral=0.
                self.yaw_integral=float(np.clip(self.yaw_integral+4.*error/60.,-bound,bound))
                wheel_w=float(np.clip(desired+1.5*error+self.yaw_integral,-1.35*bound,1.35*bound))
            else:
                self.yaw_integral=0.
                wheel_w=w
            if m.case.get("packing") and not self.parked and abs(w)>.035:
                # Under asymmetric skid friction a saturated differential can drag the
                # rig backwards even when forward correction is commanded. Give the
                # longitudinal loop priority and release turn authority as it recovers.
                deficit=abs(self.forward_speed-desired_v)
                if deficit>.035 and (moving_turn or not m.envelopes.forward or direction*(desired_v-self.forward_speed)>0.):
                    wheel_w*=max(.12,1-(deficit-.035)/.10)
            if m.case.get("packing") and m.envelopes.forward:
                if desired_v<0. and not m.envelopes.cell_grid:
                    raise ValueError("Forward-only chassis received reverse command")
                if not moving_turn: v=direction*max(0.,direction*v)
                # Brake measured forward skid during a turn. Opposed wheels may
                # need unequal torque on an asymmetrically loaded chassis. Limit
                # the correction to a fraction of the differential velocity
                # and release braking as soon as the base reaches target speed.
                overspeed=direction*(self.forward_speed-desired_v)
                if abs(w)>.035 and overspeed>.003 and direction*self.forward_speed>0.:
                    v-=direction*min(abs(wheel_w)*d["track_m"]*.45, 2.5*(overspeed-.003))
            pivoting=pivot_center is not None and not self.parked
            front=rear=1.
            if pivoting:
                c,s=math.cos(self.last_yaw),math.sin(self.last_yaw)
                dx,dy=self.pos[:2]-pivot_center[:2]
                # Raw measured pivots include their natural skid translation.
                # Fixed-centre reservations continue to request a stationary base.
                vx,vy=(np.asarray(pivot_center[2:])*self.yaw_rate if len(pivot_center)==4 else (0.,0.))
                along=dx*c+dy*s
                side=-dx*s+dy*c
                # A rear-mounted payload changes how the two axles scrub. Bias the
                # axle differentials against measured cross-track speed and error.
                lateral=(self.lateral_speed-vy+2.5*side)*math.copysign(1.,w)
                self.axle_balance=float(np.clip(self.axle_balance+12*lateral/60,-1.5,1.5))
                bias=self.axle_balance+17*lateral
                # Never unload a diagonal pair by demanding nearly all of
                # the yaw torque from one axle. The centre controller still
                # uses opposing left/right targets on each axle.
                fixed_husky=(self.i==0 and len(pivot_center)==2 and
                             bool(getattr(m,"reference_run",None)) and os.getenv("PACKING_TRIAL","all")=="all")
                if fixed_husky:
                    bias=float(np.clip(.35+1.5*bias,-.82,.8))
                front, rear = m.envelopes.forward["pivot_axle_gains"][NAMES[self.i]]
                rear=float(np.clip(rear+bias,.20,5.))
                if fixed_husky and bias<-.63:
                    # When the instantaneous centre shifts toward the front
                    # axle, stop spinning the rear tyres against the floor.
                    # Keep rolling feedback local to measured yaw instead of
                    # applying the yaw integral to both axles.
                    # Keep sufficient rolling effort to avoid locking one
                    # diagonal pair. Bound integrator wind-up on an unloaded
                    # spinning wheel and transfer braking to the loaded axle.
                    bound=2.2*m.turn_speed(self.i)
                    self.yaw_integral=float(np.clip(self.yaw_integral,-bound,bound))
                    wheel_w=float(np.clip(wheel_w,-bound,bound))
                    rear=min(rear,(abs(self.yaw_rate)+.5*abs(w)+.025)/max(abs(wheel_w),.001))
                front=float(np.clip(front-bias,.18,2.))
                # Counter longitudinal skid while leaving opposite net wheel speeds
                # on the left and right. The commanded chassis speed remains zero.
                # The two axles can have very different yaw effort. Allocate
                # longitudinal skid correction in proportion to that effort so
                # the weaker axle doesn't prevent the other from braking drift.
                # On each axle the left and right wheel targets remain opposed.
                mean_gain=(front+rear)/2
                limit=min(d["linear_limit_m_s"],.90*mean_gain*abs(wheel_w)*d["track_m"]/2)
                if fixed_husky:
                    # Bound axle trim by the differential itself. A bound on
                    # translational cruise speed can leave the loaded side
                    # driving backwards despite a stationary centre request.
                    limit=.93*mean_gain*abs(wheel_w)*d["track_m"]/2
                self.pivot_trim=float(np.clip(self.pivot_trim-(16*along+3*(self.forward_speed-vx))/60,-limit,limit))
                v=float(np.clip(self.pivot_trim+vx-3*(self.forward_speed-vx)-7*along,-limit,limit))
            else:
                self.axle_balance=0.
                self.pivot_trim=0.
            if pivot_center is None and m.case.get("packing") and m.envelopes.cell_grid:
                swept_drive=(os.getenv("PACKING_TRIAL")=="grid-route" or
                             os.getenv("PACKING_TRIAL","all")=="all" and hasattr(m,"reference_run"))
                if moving_turn and abs(desired_v)<.003:
                    # The derivative of wheel speed at zero is signed: a base
                    # skidding backward needs forward wheel torque to stop.
                    v=float(np.clip(v-2.5*(self.forward_speed-desired_v),-d["linear_limit_m_s"],d["linear_limit_m_s"]))
                elif swept_drive and desired_v and abs(w)>.02:
                    # Apply counter-torque under overspeed. Rectifying this at zero
                    # allowed reverse skid even with almost zero commanded speed.
                    brake=max(0.,direction*(self.forward_speed-desired_v))
                    opposed=abs(wheel_w)*d["track_m"]*.48
                    if brake>.004:
                        v=direction*max(-opposed,direction*desired_v-4.*brake)
                else:
                    v=direction*max(0.,direction*v) if desired_v else 0.
            if self.i==1 and desired_v and getattr(getattr(m,"envelopes",None),"full_navigation",False):
                self.piper_leading=direction==m.envelopes.arm_drive_sign[self.i]
            front_trim=v*front/mean_gain if pivoting else v
            rear_trim=v*rear/mean_gain if pivoting else v
            if pivoting and self.piper_leading:
                # The rear wheel pair bears most of the arm weight. Its mean
                # rolling speed cancels the yaw component and exposes slip.
                rates=self.arm.view.get_dof_velocities().numpy()[0]
                rear_rates=[rates[self.arm.names.index(n)] for n in self.drives if "rear" in n]
                slip=d["wheel_radius_m"]*float(np.mean(rear_rates))-self.forward_speed
                self.rear_slip=.75*self.rear_slip+.25*slip
                rear_trim=float(np.clip(rear_trim-self.rear_slip,min(0.,rear_trim),max(0.,rear_trim)))
                # Redistribute braking while retaining opposed wheels on each
                # axle. Neither axle can issue a translation during a pivot.
                front_limit=.90*front*abs(wheel_w)*d["track_m"]/2
                front_trim=float(np.clip(2*v-rear_trim,-front_limit,front_limit))
            else:
                self.rear_slip=0.
            trims=(front_trim,rear_trim)
            if self.target!=(v,wheel_w) or self.axle_gains!=(front,rear) or self.axle_trim!=trims:
                for n,attr in self.drives.items():
                    sign=-1 if "left" in n else 1
                    gain=rear if "rear" in n else front
                    axial=rear_trim if "rear" in n else front_trim
                    attr.Set(math.degrees((axial+sign*wheel_w*gain*d["track_m"]/2)/d["wheel_radius_m"]))
                self.target=(v,wheel_w)
                self.axle_gains=(front,rear)
                self.axle_trim=trims

        def state(self,wheels):
            self.pos,self.rot=transform(self.base)
            f=self.rot.Transform(Gf.Vec3d(1.,0.,0.))
            yaw=math.atan2(f[1],f[0])
            if self.last_yaw is not None:
                self.yaw_rate=.8*self.yaw_rate+.2*60*math.remainder(yaw-self.last_yaw,2*math.pi)
            self.last_yaw=yaw
            if self.last_xy is not None:
                dx,dy=self.pos[:2]-self.last_xy
                self.lateral_speed=.75*self.lateral_speed+.25*60*(-dx*math.sin(yaw)+dy*math.cos(yaw))
                self.forward_speed=.75*self.forward_speed+.25*60*(dx*math.cos(yaw)+dy*math.sin(yaw))
            self.last_xy=self.pos[:2].copy()
            if self.arm is not None:
                self.angles=self.arm.read()
            elif wheels:
                for n,path in self.children.items():
                    q=self.rot.GetInverse()*transform(path)[1]
                    delta=self.prev.get(n,q).GetInverse()*q
                    self.angles[n]+=math.remainder(2*math.atan2(delta.GetImaginary()[1],delta.GetReal()),2*math.pi)
                    self.prev[n]=q
            return (float(self.pos[0]),float(self.pos[1]),yaw)

        def scan(self):
            data=self.sensor.get_sensor_reading()
            if not data.is_valid or data.ray_count!=len(self.dirs):
                return None
            paths=np.asarray([str(p) for p in data.hit_prim_paths])
            origins=np.asarray(data.ray_origins_world)
            ends=np.asarray(data.ray_end_points_world)
            dist=np.linalg.norm(ends-origins,axis=1)
            rotate=np.asarray(Gf.Matrix3d(self.rot))
            directions=self.dirs @ rotate
            if self.mask is None and not m.case.get("packing"):
                mask=[]
                for origin,v in zip(origins,directions):
                    hit=query.raycast_closest(tuple(origin),tuple(v),1.5)
                    mask.append(hit["hit"] and str(hit["collision"]).startswith(self.root+"/"))
                self.mask=np.array(mask)
            dist[np.isin(paths,["","None","/"])|(dist>=25)]=np.inf
            hidden=np.char.startswith(paths,self.root+"/")|(dist<.05)
            for item in getattr(self,"carried",()):
                hidden|=np.char.startswith(paths,"/Packing/"+item+"/")|(paths=="/Packing/"+item)
            dist[hidden if m.case.get("packing") else self.mask|hidden]=np.nan
            if m.case.get("packing"):
                finite=np.isfinite(dist)&(dist>0.)
                # RTX/PhysX supplies world endpoints from the acquisition, even while the base turns.
                directions[finite]=(ends[finite]-origins[finite])/dist[finite,None]
                raw=(float(data.time),origins[0,:2],directions[:,:2],dist)
                peer="/World/"+NAMES[1-self.i]
                reserved=np.char.startswith(paths,peer+"/")|(paths==peer)
                for item in getattr(self,"peer_carried",()):
                    carried="/Packing/"+item
                    reserved|=np.char.startswith(paths,carried+"/")|(paths==carried)
                self.peer_ray_count=int(np.count_nonzero(reserved&finite))
                self.obstacle_scan=(*raw[:3],np.where(reserved,np.nan,dist))
                self.ray_paths=paths
                return raw
            return float(data.time),origins[0,:2],directions[:,:2],dist

    if m.case.get("packing"):
        from grasp_pose import ready_joints
        m.ready_joints=ready_joints(m)
        for i,model in enumerate(m.models):
            model["initial_joints"]=m.ready_joints[i]
    rigs=[Rig(i) for i in range(2)]
    station=None
    if m.case.get("packing"):
        from packing_task import Packing
        station=Packing(stage,m,rigs,transform)
    contacts=Counter()
    task=None
    sample_support=station is not None and (station.trial in ("grid-route","grid-step","grid-retreat","grid-turn-straight")
                                              or args.probe and station.continuous)
    wheel_bodies={path:(rig,joint) for rig in rigs for joint,path in rig.children.items()} if sample_support else {}
    def report(headers,data):
        for hdr in headers:
            pair=tuple(sorted(str(PhysicsSchemaTools.intToSdfPath(cid)) for cid in (hdr.collider0,hdr.collider1)))
            contacts[pair]+=1
            if wheel_bodies and hdr.num_contact_data and any(path.startswith("/World/Corridor/floor_") for path in pair):
                for actor in (hdr.actor0,hdr.actor1):
                    wheel=wheel_bodies.get(str(PhysicsSchemaTools.intToSdfPath(actor)))
                    if wheel is None: continue
                    rig,joint=wheel
                    for index in range(hdr.contact_data_offset,hdr.contact_data_offset+hdr.num_contact_data):
                        sample=data[index]
                        rig.ground_impulse[joint]+=abs(sum(a*b for a,b in zip(sample.normal,sample.impulse)))
                    rig.ground_points[joint]+=hdr.num_contact_data
            if station and hdr.num_contact_data:
                contact_time=float(Sim.get_simulation_time())
                if station.contact(pair,contact_time):
                    points=[]
                    for index in range(hdr.contact_data_offset,hdr.contact_data_offset+hdr.num_contact_data):
                        sample=data[index]
                        points.append(dict(position_world_m=list(sample.position),
                                           separation_m=float(sample.separation),impulse_Ns=list(sample.impulse)))
                    actors=[str(PhysicsSchemaTools.intToSdfPath(cid)) for cid in (hdr.actor0,hdr.actor1)]
                    station.contact_manifolds[str(pair)]=dict(time_s=contact_time,rigid_bodies=actors,points=points)
    subscription=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(report)
    station.toolbar = Toolbar(stage) if args.gui else None
    timeline=omni.timeline.get_timeline_interface()
    Sim.set_physics_dt(1/60.)
    timeline.play()
    app.update()
    timeline.set_auto_update(False)
    if m.articulated:
        from articulation import ArmRig
        for i,rig in enumerate(rigs):
            rig.arm=ArmRig(rig.base,m.models[i])
            rig.angles=rig.arm.read()

    try:
        station.run(app,Sim,args)
        validate_result(state_directory)
        if station.toolbar is not None:
            station.toolbar.physics(station.now, station.location, validated=True)
            hold_final_view(app)
    finally:
        station.ik_pool.shutdown(wait=True,cancel_futures=True)
        station.core.close()
        timeline.stop()

try:
    run()
except BaseException as error:
    report_failure(error)
    traceback.print_exc()
    app.close(exit_code=1)
    raise
else:
    app.close()
