"""Truth-pose arm trajectories. A fixed constraint can engage only at a measured contact."""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Gf,Usd,UsdGeom,UsdPhysics,PhysxSchema
from box_world import quat,urdf_pose
from kinematics import Chain,matrix
import robotiq
import robotiq_motion as rq
from assets import CFG,ROOT,kind,model
from xml.etree import ElementTree as ET

from pose_policy import UR_HOME
DIR_DOWN=Rotation.from_euler("x",math.pi)
def body_path(stage,root,name):
    body,=[p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName()==name and p.HasAPI(UsdPhysics.RigidBodyAPI)]
    return str(body.GetPath())

def ur_setup(stage,initial):
    path="/World/ur5e"
    obj=UsdGeom.Xform.Define(stage,path)
    obj.GetPrim().GetReferences().AddReference(str(ROOT/"models/ur5e/ur5e.usdc"))
    obj.AddTranslateOp().Set(tuple(CFG["ur_base"]))
    base=body_path(stage,path,"base_link_inertia")
    for p in Usd.PrimRange(obj.GetPrim()):
        if p.IsA(UsdPhysics.RevoluteJoint):
            name=p.GetName()
            drv=UsdPhysics.DriveAPI.Apply(p,"angular")
            drv.CreateMaxForceAttr(150 if "shoulder" in name or "elbow" in name else 28)
            drv.CreateStiffnessAttr(140.)
            drv.CreateDampingAttr(9.)
            drv.CreateTargetPositionAttr(math.degrees(initial[name]))
            PhysxSchema.JointStateAPI.Apply(p,"angular").CreatePositionAttr(math.degrees(initial[name]))
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)
    # Root translation belongs to the enclosing articulation. PhysX composes its fixed anchor.
    wrist=body_path(stage,path,"wrist_3_link")
    file=ROOT/"models/ur5e/ur5e.urdf"
    from robotiq import install
    install(stage,wrist,urdf_pose(ET.parse(file),"tool0",{},"wrist_3_link"))
    return base

class Arm:
    def __init__(self,scene,idx,side=None):
        self.s,self.i,self.side=scene,idx,side
        root=("/World/husky_panda","/World/jackal_piper","/World/ur5e")[idx]
        ur=idx==2
        self.rig=scene.ur if ur else scene.rigs[idx].arm
        fname=ROOT/"models/ur5e/ur5e.urdf" if ur else scene.m.model_dir/root.split("/")[-1]/"description.urdf"
        self.tcp=("tool0" if ur else "fer_hand_tcp" if idx==0 else side+"_tcp_link")
        self.chain=Chain(fname,self.tcp)
        tip="wrist_3_link" if ur else "fer_link7" if idx==0 else side+"_link6"
        self.body=body_path(scene.stage,root,tip)
        self.local=urdf_pose(ET.parse(fname),self.tcp,{},tip)
        if ur:
            tool=matrix((0,0,robotiq.TOOL))
            self.chain.end=self.chain.end@tool
            self.local=self.local@tool
        self.rest={n:self.rig.rest[n] for n in self.chain.names}
        self.fingers=robotiq.FINGERS if ur else (["fer_leftfinger","fer_rightfinger"] if idx==0 else [side+"_gripper_link1",side+"_gripper_link2"])
    def tcp_world(self):
        return self.s.pose(self.body)@self.local
    def base_pose(self):
        return matrix(CFG["ur_base"]) if self.i==2 else self.s.pose(self.s.rigs[self.i].base)

    def solve(self,target,accept=None):
        import time
        if not hasattr(self,"solutions"): self.solutions={}
        for attempt in range(3):
            local=np.linalg.inv(self.base_pose())@target
            state=self.rig.read()
            q=np.array([state[n] for n in self.chain.names])
            key=tuple(local.round(3).ravel())
            cached=self.solutions.get(key)
            def valid(solution,goal):
                tcp=self.chain.fk(solution)
                return (np.linalg.norm(tcp[:3,3]-goal[:3,3])<.0055 and
                        Rotation.from_matrix(tcp[:3,:3].T@goal[:3,:3]).magnitude()<.065)
            if cached is not None and np.max(np.abs(q-cached))<.45 and valid(cached,local) and (accept is None or accept(cached)):
                return dict(zip(self.chain.names,cached))
            # The worker owns numeric snapshots only. USD and PhysX are read on the simulation thread.
            def numeric(goal,seed):
                start=time.perf_counter()
                result=self.chain.solve(goal,seed,accept)
                return result,time.perf_counter()-start
            self.s.ik_pending.add(self.tcp)
            try:
                future=self.s.ik_pool.submit(numeric,local,q)
                yield  # 계산 시간과 무관하게 다음 물리 단계에서 결과를 읽는다.
                solution,duration=future.result()
            finally:
                self.s.ik_pending.discard(self.tcp)
            self.s.ik_wall.append(duration)
            if valid(solution,np.linalg.inv(self.base_pose())@target):
                if len(self.solutions)>256: self.solutions.clear()
                self.solutions[key]=solution
                return dict(zip(self.chain.names,solution))
        raise ValueError(self.tcp+" IK 계산 중 기준 자세 변경")
    def jaws(self,width):
        if self.i==2: return {robotiq.MOTOR:robotiq.angle(width)}
        if self.i==0: return dict(fer_finger_joint1=width/2,fer_finger_joint2=width/2)
        return {self.side+"_gripper_joint1":width/2,self.side+"_gripper_joint2":-width/2}

def motion(s,commands,allow_contact=False,seated=None,arm_support=None,*,retain_target=False):
    start=s.now
    measurements=[a.rig.read() for a,_ in commands]
    if (len(commands)==1 and commands[0][0].i==0 and not allow_contact and not seated and
            not arm_support and max(abs(measurements[0][n]-v) for n,v in commands[0][1].items())<.001 and
            max(abs(commands[0][0].rig.target[n]-v) for n,v in commands[0][1].items())<.001):
        from feedback_guard import note
        note(s,0,"joint","already_at_target",joints=list(commands[0][1]))
        return
    from control_clock import motion_commands
    commands=yield from motion_commands(s,commands)
    start=s.now
    measurements=[a.rig.read() for a,_ in commands]
    states=[dict(a.rig.target) for a,_ in commands] if retain_target else measurements
    supported=set()
    timings=[dict(tcp=a.tcp,issued_s=s.now,first_feedback_s=None,joint_target=dict(goal),
                  measured_start={n:float(state[n]) for n in goal})
             for (a,goal),state in zip(commands,measurements)]
    s.arm_motion.extend(timings)
    duration=max(.32,max(abs(q-state[n])/(.035 if ("finger" in n or "gripper" in n) else .85) for (_,goal),state in zip(commands,states) for n,q in goal.items()))
    while True:
        for row,(arm,goal),initial in zip(timings,commands,measurements):
            if row["first_feedback_s"] is None:
                measured=arm.rig.read()
                if any(abs(measured[n]-initial[n])>.002 for n in goal): row["first_feedback_s"]=s.now
        if seated is not None and seated():
            # A new setpoint at the deflected measured joint angles would
            # apply the weight of the arm a second time at touchdown.
            if retain_target: return
            for arm,goal in commands:
                feedback=arm.rig.read()
                arm.rig.target.update({joint:feedback[joint] for joint in goal})
                arm.rig.apply()
            return
        u=min(1.,(s.now-start)/duration)
        smooth=u*u*(3-2*u)
        for (arm,goal),state in zip(commands,states):
            if arm_support and (arm in supported or arm_support(arm)):
                if arm not in supported:
                    feedback=arm.rig.read()
                    arm.rig.target.update({n:feedback[n] for n in goal})
                    arm.rig.apply()
                    supported.add(arm)
                continue
            arm.rig.target.update({n:state[n]+(v-state[n])*smooth for n,v in goal.items()})
            arm.rig.apply()
        if u>=1.:
            if allow_contact or all(all(abs(a.rig.read()[n]-v)<(.006 if "finger" in n or "gripper" in n else .056) for n,v in g.items()) for a,g in commands if a not in supported):
                return
            if s.now-start>duration+2.5:
                from feedback_guard import settled_joint
                if len(commands)==1 and not seated and not arm_support and settled_joint(s,*commands[0]):
                    return
                errors=[(n,round(float(v),3),round(float(a.rig.read()[n]),3)) for a,g in commands for n,v in g.items() if abs(a.rig.read()[n]-v)>.035]
                roots={"/World/"+s.actor(a.i)+"/" for a,_ in commands}
                contacts=sorted({(n,p.rsplit("/",1)[-1]) for (n,p),t in s.recent.items()
                                 if t>=s.now-.25 and any(p.startswith(root) for root in roots)})
                raise ValueError(f"관절 목표·피드백 {errors}, 작업 팔의 물체·책상 접촉 {contacts}")
        yield

def to(s,arms,targets,seated=None,arm_support=None):
    commands=[]
    for arm,target in zip(arms,targets):
        commands.append((arm,(yield from arm.solve(target))))
    guard=getattr(s,"driver_insertion",None)
    if guard is not None and len(commands)==1 and arms[0] is guard.arm:
        guard.check_motion(s,commands[0][1])
    yield from motion(s,commands,seated=seated,arm_support=arm_support)

def fixed(s,name,a,b):
    j=UsdPhysics.FixedJoint.Define(s.stage,"/Packing/Constraints/"+name)
    j.CreateExcludeFromArticulationAttr(True)
    j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    rel=np.linalg.inv(s.pose(a))@s.pose(b)
    j.CreateLocalPos0Attr(Gf.Vec3f(*rel[:3,3]))
    j.CreateLocalRot0Attr(quat(rel))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    j.CreateLocalRot1Attr(Gf.Quatf(1))
    return str(j.GetPath())

def lifted(poses,z):
    result=[p.copy() for p in poses]
    for p in result: p[2,3]+=z
    return result

def targets(name,obj,arms):
    if arms[0].i==2: return [rq.pinch(name,obj)]
    from grasp_pose import frames_for
    return frames_for(name,obj,arms[0].i)

def pick(s,name,arms):
    """성공 실행과 동일하게 시뮬레이션의 물체 자세에서 목표를 만든다."""
    import time
    row=dict(actor=s.actor(arms[0].i),target=name,method="legacy",start=s.now)
    tic=time.monotonic()
    s.pick_attempts.append(row)
    try:
        frames=targets(name,s.pose("/Packing/"+name),arms)
        yield from execute_pick(s,name,arms,frames)
        row["lifted"]=True
    except ValueError as exc:
        row["error"]=str(exc)
        raise
    finally:
        row.update(end=s.now,assisted=bool(s.attachments.get(name)),wall_s=time.monotonic()-tic)

def clear_driver_from_table(scene,arm,name):
    """Wait for the actual underside to clear both PhysX contact shells before retracting."""
    from assets import table_size
    from stack_support import CONTACT_OFFSET

    table=scene.stage.GetPrimAtPath("/Packing/table1")
    to_table=np.linalg.inv(np.array(UsdGeom.XformCache().GetLocalToWorldTransform(table)).T)
    vertices=np.vstack([v for v,_ in model(name)])
    top=table_size("table1")[2]
    for attempt in range(2):
        deadline=scene.now+.65
        since=None
        while scene.now<deadline:
            local=to_table@scene.pose("/Packing/"+name)
            gap=float(np.min(vertices@local[2,:3]+local[2,3])-top)
            if gap>2*CONTACT_OFFSET and not scene.touched(name,"table1"):
                if since is None: since=scene.now
                elif scene.now-since>=.08:
                    scene.log(2,f"TABLE_CLEAR {name} lowest_gap={gap:.4f}m")
                    return
            else:
                since=None
            yield
        if attempt==0:
            # Correct vertically at the measured pad pose while still gripping.
            # Keep the loaded wrist out of lateral motion until the support is clear.
            goal=arm.tcp_world()
            goal[2,3]+=max(.008,2*CONTACT_OFFSET-gap+.005)
            yield from to(scene,[arm],[goal])
    raise ValueError(f"{name} 상판 최저점 이격 또는 접촉 해소 미확인 {gap:.4f} m")


def execute_pick(s,name,arms,frames):
    panda_cable=arms[0].i==0 and kind(name)=="cable"
    piper_solid=arms[0].i==1 and kind(name) in ("driver","camera")
    driver_route=None
    if arms[0].i==2:
        yield from rq.open_before(s,arms[0],name)
    if arms[0].i==0 and kind(name)=="tape_2" and "shuttle" in CFG:
        arm=arms[0]
        try:
            yield from arm.solve(lifted(frames,.12)[0])
            yield from arm.solve(lifted(frames,.105)[0])
        except ValueError:
            # A circular rim admits a pinch on its near side from the measured
            # return berth. Keep the same radial band and grasp height.
            obj=s.pose("/Packing/"+name)
            delta=arm.base_pose()[:2,3]-obj[:2,3]
            radial=frames[0][:2,3]-obj[:2,3]
            yaw=math.atan2(delta[1],delta[0])-math.atan2(radial[1],radial[0])
            turn=Rotation.from_euler("z",yaw)
            frame=frames[0].copy()
            frame[:3,3]=obj[:3,3]+turn.apply(frame[:3,3]-obj[:3,3])
            pitch=math.copysign(10.,radial[0])
            frame[:3,:3]=(turn*Rotation.from_euler("y",pitch,degrees=True)).as_matrix()@frame[:3,:3]
            frames=[frame]
            for height in (.12,.037,0.,.105):
                yield from arm.solve(lifted(frames,height)[0],accept=lambda q: True)
            s.log(0,f"RIM_APPROACH {name} near-side azimuth={math.degrees(yaw):.1f} deg, wrist tilt change={pitch:.1f} deg")
    if kind(name)=="carton" or panda_cable: s.rigs[arms[0].i].park(True)
    if arms[0].i!=2:
        entry_width=.032 if kind(name)=="carton" and CFG.get("lifting_tab") else .075
        if piper_solid and kind(name)=="camera":
            # A diagonal grasp on this body closes at 68 mm. The OEM joint
            # pair opens to 100 mm, leaving clearance for the approach.
            entry_width=.085
        if arms[0].i==0 and kind(name)=="tape_2" and "shuttle" in CFG:
            rim=CFG["objects"]["tape_2"]
            entry_width=(rim["size"][0]-rim["bore"])/2+.032
        yield from motion(s,[(a,a.jaws(entry_width)) for a in arms])
    s.log(arms[0].i,"PREGRASP "+name)
    handle_joints=None
    if arms[0].i==0 and name=="box1" and s.handoff_hold is not None:
        from panda_motion import short_pickup
        frames,handle_joints=yield from short_pickup(s,arms[0],name,frames[0])
    above=lifted(frames,.085 if arms[0].i==1 else .12)
    if arms[0].i==2:
        yield from to(s,arms,[rq.high_pose(name,frames[0],.12)])
    elif driver_route is not None:
        driver_approach_joints=[]
        for waypoint in driver_route[:-1]:
            joints=yield from arms[0].solve(waypoint)
            yield from motion(s,[(arms[0],joints)])
            driver_approach_joints.append(joints)
    elif handle_joints is not None:
        yield from motion(s,[(arms[0],handle_joints)])
    elif arms[0].i==0 and kind(name)!="carton" and np.linalg.norm(arms[0].tcp_world()[:3,3]-above[0][:3,3])>.18:
        from panda_motion import approach
        yield from approach(s,arms[0],above[0])
    else:
        yield from to(s,arms,above)
    s.log(arms[0].i,"APPROACH "+name)
    if kind(name)=="carton":
        # Enter the folded handle from above or the side-wall hole from outside.
        outside=lifted(frames,.035) if CFG.get("lifting_tab") else [p@matrix((0,0,-.055)) for p in frames]
        yield from to(s,arms,outside)
    approach=lifted(frames,.037)
    if arms[0].i!=2 and kind(name)!="carton":
        yield from to(s,arms,approach)
    if arms[0].i==2:
        yield from rq.align(s,arms[0],name,frames[0])
    elif piper_solid:
        # Measure gravity deflection over the target before the final descent.
        # A low object gives little clearance under either fingertip.
        biased=[t.copy() for t in frames]
        for step in range(3):
            yield from s.delay(.10)
            reference=frames if step else approach
            deltas=[ref[:3,3]-a.tcp_world()[:3,3] for ref,a in zip(reference,arms)]
            s.log(1,f"PINCH_ALIGNMENT {name} delta_map={np.round(deltas,4).tolist()}")
            if any(np.linalg.norm(d)>.032 for d in deltas):
                raise ValueError(f"{name} 파지 접근 자세 피드백 오차 {np.round(deltas,4)}")
            if step and max(np.linalg.norm(d) for d in deltas)<.0025: break
            for target,d in zip(biased,deltas): target[:3,3]+=.85*d
            yield from to(s,arms,biased)
    else:
        yield from to(s,arms,frames)
    if kind(name)=="carton":
        biased=[t.copy() for t in frames]
        for attempt in range(5):
            yield from s.delay(.10)
            deltas=[t[:3,3]-arm.tcp_world()[:3,3] for arm,t in zip(arms,frames)]
            errors=[float(np.linalg.norm(delta)) for delta in deltas]
            contacts={a.tcp:[part for part in a.fingers if s.touched(name,part)] for a in arms}
            s.log(arms[0].i,f"HANDLE_ALIGNMENT {name} delta_map={np.round(deltas,4).tolist()} contacts={contacts}")
            if max(errors)<.012: break
            if attempt==4 or max(errors)>.075:
                raise ValueError(f"{name} 손잡이 진입 오차 {np.round(errors,4)} m, 접촉 {contacts}")
            for target,delta in zip(biased,deltas): target[:3,3]+=.7*delta
            yield from to(s,arms,biased)
    s.log(arms[0].i,"ENGAGE "+name)
    open_width={a:a.rig.read().get((a.side or "")+"_gripper",0.) for a in arms}
    if arms[0].i==2:
        yield from rq.close(s,arms[0],name)
    else:
        yield from motion(s,[(a,a.jaws(.006)) for a in arms],True)
    if not (arms[0].i==2 and name in ("driver","camera")): yield from s.delay(.18)
    for a,f in zip(arms,frames):
        residual=np.linalg.norm(a.tcp_world()[:3,3]-f[:3,3])
        if residual>.032: raise ValueError(f"{name} {a.tcp} 닫힘 후 실측 TCP 오차 {residual:.4f} m")
        required=a.fingers
        touches=[s.touched(name,part) for part in required]
        s.log(a.i,f"GRASP_CONTACT {name} tcp={a.tcp} contacts={dict(zip(required,touches))}")
        if not any(touches):
            raise ValueError("NO_PHYSICAL_CONTACT "+name+" "+a.tcp)
        if a.i==2 or kind(name) in ("little_box","driver","camera"):
            if not all(touches):
                raise ValueError(f"{name} {a.tcp} 양측 손가락 또는 흡착 패드 접촉 미확인 {touches}")
        if not all(touches):
            # Small shop items can sit between narrow PiPER tips without two simultaneous
            # PhysX manifold events. Qualify this separately as a virtual gripper fixture.
            actual=s.pose("/Packing/"+name)
            expected=targets(name,actual,arms)[arms.index(a)]
            residual=np.linalg.norm(a.tcp_world()[:3,3]-expected[:3,3])
            q=a.rig.read()
            width=(q["fer_finger_joint1"]+q["fer_finger_joint2"] if a.i==0 else q.get((a.side or "")+"_gripper",1.))
            if kind(name)=="carton" and (not any(touches) or residual>.012 or not .002<=width<=.035):
                raise ValueError(f"{name} 손잡이 접촉 {touches}, TCP 오차 {residual:.4f} m, 폭 {width:.4f} m")
            # A one-sided fixture needs a real contact, positive closure feedback
            # and the measured rim target between the two jaws.
            clamped_rim=(a.i==1 and kind(name) in ("cable","tape_2") and any(touches)
                and width>0 and open_width[a]-width>=.018 and residual<=.012
                and abs((np.linalg.inv(a.tcp_world())@expected)[1,3])<width/2)
            if a.i==2 or (not clamped_rim and (residual>.019 or not -.002<=width<=.045)):
                raise ValueError(f"{name} 접촉 {touches}, 실측 TCP 오차 {residual:.4f} m, 개방 폭 {width:.4f} m")
            s.log(a.i,f"FIXTURE {name} TCP={residual:.4f} width={width:.4f} contacts={touches}")
    obj="/Packing/"+name
    s.attachments[name]=[fixed(s,name+str(i),a.body,obj) for i,a in enumerate(arms)]
    # Keep the pad's contact active on stacked workpieces so there is no
    # sudden reappearance of overlapping shapes when vacuum is released.
    on_stack=arms[0].i==2 and any(name in spec.get("stacked_on",{}) for spec in CFG["cartons"].values())
    if kind(name) in ("little_box","driver","camera") or on_stack:
        for path in s.attachments[name]:
            UsdPhysics.FixedJoint.Get(s.stage,path).CreateCollisionEnabledAttr(True)
    if name in s.nests:
        s.stage.RemovePrim(s.nests.pop(name))
    s.offset[name]=[np.linalg.inv(s.pose(obj))@a.tcp_world() for a in arms]
    s.owner[name]=s.actor(arms[0].i)
    s.location[name]="gripped"
    s.arm_for[name]=arms
    before=s.pose(obj)[2,3]
    if arms[0].i==2 and (name=="driver" or kind(name)=="tape_2"):
        yield from to(s,arms,lifted(frames,.031))
        yield from to(s,arms,[rq.high_pose(name,frames[0],.105)])
    elif driver_route is not None:
        # Retrace the measured approach on its above-table elbow branch.
        # Solving the return anew at full reach can select an elbow-down branch.
        yield from motion(s,[(arms[0],driver_approach_joints[-1])])
        yield from clear_driver_from_table(s,arms[0],name)
        for joints in reversed(driver_approach_joints[:-1]):
            yield from motion(s,[(arms[0],joints)])
    elif piper_solid:
        arm=arms[0]
        goal=lifted(frames,.105)[0]
        try:
            joints=yield from arm.solve(goal)
        except ValueError:
            # Clear the worktop vertically first. Pull a long-reach payload
            # towards the chassis while completing the rise with the same grip.
            yield from to(s,arms,lifted(frames,.055))
            clearance=s.pose(obj)[2,3]-before
            if clearance<.030: raise ValueError(f"{name} 상판 이탈 실측 {clearance:.4f} m")
            axis=arm.base_pose()[:2,0].copy()
            axis/=np.linalg.norm(axis)
            toward=math.copysign(1.,np.dot(arm.base_pose()[:2,3]-goal[:2,3],axis))*axis
            for distance in (.015,.030,.045,.060):
                retracted=goal.copy()
                retracted[:2,3]+=distance*toward
                try: joints=yield from arm.solve(retracted)
                except ValueError: continue
                s.log(1,f"LIFT_RETREAT {name} rise={clearance:.3f}m retreat={distance:.3f}m")
                break
            else: raise ValueError(f"{name} 실측 정차 자세에서 들어올림·후퇴 IK 실패")
        yield from motion(s,[(arm,joints)])
    else:
        yield from to(s,arms,lifted(frames,.105))
    rise=s.pose(obj)[2,3]-before
    if panda_cable and rise<.075:
        # At full reach the skid base pitches and the measured TCP can lag its FK goal.
        # Command a bounded vertical correction from feedback while preserving the grasp.
        for _ in range(3):
            yield from s.delay(.18)
            rise=s.pose(obj)[2,3]-before
            if rise>=.075: break
            s.log(0,f"LIFT_CORRECTION {name} measured={rise:.4f}m")
            if rise<.008: break
            delta=min(.045,.105-rise)
            yield from to(s,arms,lifted([a.tcp_world() for a in arms],delta))
        yield from s.delay(.18)
        rise=s.pose(obj)[2,3]-before
    if rise<.075: raise ValueError(f"{name} 들어올리기 실측 {rise:.4f} m, 최소 0.075 m")
    s.log(arms[0].i,f"LIFTED {name} {rise:.3f}m")
    s.location[name]="carried"
    s.lifted.add(name)
    if arms[0].i==2: rq.log(s,arms[0],name,'lift',rise=rise)

def place_batch(s,jobs,destinations):
    """Keep both measured grasps through a common approach and supported release."""
    if len(jobs)!=2 or len(destinations)!=2 or {arm.side for _,arm in jobs}!={"left","right"}:
        raise ValueError("두 Piper의 독립 파지와 두 인계 위치가 필요합니다")
    if any(s.owner[name]!=s.actor(1) or name not in s.lifted or not s.attachments.get(name)
           for name,_ in jobs):
        raise ValueError("동시 인계 전 양팔의 실측 파지 확인 실패")
    rig="/World/"+s.actor(1)+"/"
    cargo=tuple("/Packing/"+name+"/" for name,_ in jobs)
    began=s.now
    for _ in paired_placement(s,jobs,destinations):
        for (body,other),stamp in s.recent.items():
            if stamp>=began and body in CFG["cartons"] and (other.startswith(rig) or other.startswith(cargo)):
                raise ValueError(f"양팔 인계 중 상자 충돌 {body}: {other}")
            if stamp>=began and "/Packing/"+body+"/" in cargo and other.startswith(cargo):
                raise ValueError(f"동시 인계 도중 두 물체 접촉 {body} {other}")
        yield

def paired_placement(s,jobs,destinations):
    """Follow the table's short-edge clearance before entering the paired slots."""
    from scipy.spatial.transform import Slerp
    names,arms=zip(*jobs)
    s.rigs[1].park(True)
    goals=[dst@s.offset[name][0] for name,dst in zip(names,destinations)]
    def supported(arm):
        i=arms.index(arm)
        pose=s.pose("/Packing/"+names[i])
        delta=pose[:3,3]-destinations[i][:3,3]
        tilt=Rotation.from_matrix(pose[:3,:3].T@destinations[i][:3,:3]).magnitude()
        return (s.touched(names[i],"table1") and np.linalg.norm(delta[:2])<.012
                and abs(delta[2])<.009 and tilt<.09)
    s.log(1,"PREPLACE_BATCH "+" ".join(names))
    # Orient the cargo while it is still high, outside the carton closest to
    # the table's short edge. Both fixed slots are then approached vertically.
    table_prim=s.stage.GetPrimAtPath("/Packing/table1")
    table=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(table_prim)).T
    outward=table[:2,0]
    half_length=max(CFG["table_size"][:2])/2
    short_edge=table[:2,3]+half_length*outward
    width=max(CFG["objects"][kind(n)]["size"][1] for n in names)
    # Cross the full height of the adjacent carton before descending.
    # Its near corner passes under the wrist housing on the inward arc.
    crossing_height=CFG["carton_size"][2]
    preplace=lifted(goals,crossing_height)
    clearance=[]
    lease=[]
    for name,arm,slot,tip in zip(names,arms,destinations,preplace):
        measured=arm.rig.read()
        start=arm.base_pose()@arm.chain.fk([measured[n] for n in arm.chain.names])
        distance=float(np.dot(short_edge-slot[:2,3],outward))+width/2
        xyz=.2*start[:3,3]+.8*tip[:3,3]
        xyz[:2]+=distance*outward
        # Keep the two wrist cameras apart while both tools pitch down.
        lateral=table[:2,1]
        outward_side=np.sign(np.dot(slot[:2,3]-np.mean([d[:2,3] for d in destinations],axis=0),lateral))
        xyz[:2]+=outward_side*width/2*lateral
        xyz[2]=tip[2,3]+CFG["handoff"].get("paired_clearance_lift_m",.11)
        # With the two current tools, orient the loads outside the counter
        # before both wrists extend past the nearby carton.
        fraction=CFG["handoff"].get("paired_clearance_orientation_fraction",.5)
        rotation=Slerp([0.,1.],Rotation.from_matrix([start[:3,:3],tip[:3,:3]]))(fraction)
        clearance.append(matrix(xyz,rotation))
        lease.extend([start,s.pose(s.links[1][arm.side+"_link1"])])
        half=np.array(CFG["objects"][kind(name)]["size"][:2])/2
        for x in (-half[0],half[0]):
            for y in (-half[1],half[1]):
                lease.append(slot@matrix((x,y,0.)))
    yield from s.zone(1,[*lease,*clearance,*destinations])
    s.paired_handoff=dict(approach_s=s.now,base=list(s.poses[1]),crossing_height_m=crossing_height,
                          raised_map=[g.tolist() for g in preplace],clearance_map=[g.tolist() for g in clearance],items={})
    for (name,arm),dst in zip(jobs,destinations):
        s.paired_handoff["items"][name]=dict(tcp=arm.tcp,goal_map=dst.tolist(),
                                             grasp_to_tool=s.offset[name][0].tolist())
    yield from to(s,arms,clearance)
    yield from to(s,arms,preplace)
    for height in (crossing_height/2,.030,.012):
        yield from to(s,arms,lifted(goals,height))
    s.log(1,"LOWER_BATCH "+" ".join(names))
    s.paired_handoff["lower_s"]=s.now
    corrected=[g.copy() for g in goals]
    for attempt in range(5):
        yield from to(s,arms,corrected,arm_support=supported)
        yield from s.delay(.10)
        if all(supported(arm) for arm in arms): break
        for i,(name,arm) in enumerate(jobs):
            if supported(arm): continue
            pose=s.pose("/Packing/"+name)
            delta=destinations[i][:3,3]-pose[:3,3]
            turn=Rotation.from_matrix(destinations[i][:3,:3]@pose[:3,:3].T)
            if np.linalg.norm(delta)>.055 or turn.magnitude()>.35:
                raise ValueError(f"{name} 동시 인계 자세 잔차 {delta.round(3)}, {turn.magnitude():.3f}")
            corrected[i][:3,3]+=.8*delta
            # Comply with actual tabletop height under the grasped ring.
            if abs(delta[2])<.003 and not s.touched(name,"table1"):
                corrected[i][2,3]-=.0015
            corrected[i][:3,:3]=Rotation.from_rotvec(.65*turn.as_rotvec()).as_matrix()@corrected[i][:3,:3]
    else: raise ValueError("양팔 운반 물체의 동시 지지 미확인 "+str([supported(a) for a in arms]))
    s.log(1,"SUPPORTED_BATCH "+" ".join(names))
    # No physics tick elapses between releasing the two contact constraints.
    proof=s.paired_handoff["items"]
    for name in names:
        for joint in s.attachments.pop(name):
            if not s.stage.RemovePrim(joint): raise ValueError(name+" 파지 해제 실패")
        proof[name].update(supported=True,released_s=s.now)
        s.owner[name]=None
        s.location[name]="release_pending"
    s.log(1,"RELEASE_BATCH "+" ".join(names))
    opening=len(s.arm_motion)
    yield from motion(s,[(arm,arm.jaws(.085 if kind(name)=="camera" else .075)) for name,arm in jobs])
    for (name,arm),row in zip(jobs,s.arm_motion[opening:opening+2],strict=True):
        measured=arm.rig.read()
        width=measured[arm.side+"_gripper_joint1"]-measured[arm.side+"_gripper_joint2"]
        if (row["tcp"]!=arm.tcp or row["issued_s"]!=proof[name]["released_s"]
                or row["first_feedback_s"] is None or width<.065):
            raise ValueError(f"{name} 동시 개방·손가락 피드백 미확인 {width:.4f}m")
        proof[name].update(open_command_s=row["issued_s"],open_feedback_s=row["first_feedback_s"],
                           open_width_m=float(width),open_confirmed_s=s.now)
    clear=[a.tcp_world().copy() for a in arms]
    yield from to(s,arms,lifted(clear,.035))
    yield from to(s,arms,lifted(goals,crossing_height/2))
    yield from to(s,arms,preplace)
    yield from to(s,arms,clearance)
    first=[s.pose("/Packing/"+name) for name in names]
    yield from s.delay(.20)
    for name,dst,prior in zip(names,destinations,first):
        body=s.pose("/Packing/"+name)
        drift=np.linalg.norm(body[:3,3]-prior[:3,3])
        err=np.linalg.norm(body[:3,3]-dst[:3,3])
        tilt=Rotation.from_matrix(body[:3,:3].T@dst[:3,:3]).magnitude()
        height=abs(body[2,3]-dst[2,3])
        if name in CFG["handoff"].get("measured_pickup_yaw",[]):
            from peer_geometry import _separate
            from assets import table_size
            vertices=[v for v,_ in model(kind(name))]
            def bounds(v):
                return v,0.,v.min(axis=0),v.max(axis=0)
            now=[v@body[:3,:3].T+body[:3,3] for v in vertices]
            points=np.vstack(vertices)
            motion_at_rest=np.vstack(now)-(points@prior[:3,:3].T+prior[:3,3])
            drift=float(np.linalg.norm(motion_at_rest,axis=1).max())
            local=(np.vstack(now)-table[:3,3])@table[:3,:3]
            size=np.asarray(table_size("table1"))
            edge=float(np.min(size[:2]/2-np.abs(local[:,:2]).max(axis=0)))
            height=abs(float(local[:,2].min())-size[2])
            if edge<0: raise ValueError(f"{name} 인계 시 물체 외곽의 상판 여유 {edge:.4f} m")
            for other,where in s.location.items():
                if other==name or where not in ("table1","handoff","release_pending"): continue
                other_pose=s.pose("/Packing/"+other)
                for v,_ in model(kind(other)):
                    occupied=bounds(v@other_pose[:3,:3].T+other_pose[:3,3])
                    if any(not _separate(bounds(a),occupied) for a in now):
                        raise ValueError(f"{name} 인계 시 {other} 외곽과 겹침")
            # The receiver derives its pad target from the measured pose. A
            # turn about the table normal does not tilt a settled object.
            pose_error=tilt
            tilt=math.acos(float(np.clip(body[:3,2]@table[:3,2],-1.,1.)))
            if pose_error>.18 and drift<=.002 and height<=.003 and err<=.023 and tilt<=.18:
                receiver=s.arms[2][0]
                frame=targets(name,body,[receiver])[0]
                for rise in (.12,0.,.105):
                    yield from receiver.solve(lifted([frame],rise)[0])
                s.log(1,f"MEASURED_HANDOFF {name} pose_error={pose_error:.3f} tilt={tilt:.3f} edge={edge:.4f}m")
        # PhysX stops reporting persistent contact when a settled rigid body
        # sleeps. Require the supported release above, then stable tabletop height.
        if drift>.002 or height>.003 or err>.023 or tilt>.18:
            raise ValueError(f"{name} 동시 해제 후 안착 실패 drift={drift:.4f} height={height:.4f} err={err:.4f} tilt={tilt:.3f}")
        proof[name].update(settled_s=s.now,settled_xyz=body[:3,3].tolist(),drift_m=float(drift),height_error_m=float(height))
        s.log(1,f"BATCH_SETTLED {name} drift={drift:.4f} height={height:.4f}")


def place(s,name,arms,destination,support):
    if name=="driver" and arms[0].i==2 and support in CFG["cartons"]:
        from driver_insertion import DriverInsertion
        table=UsdGeom.XformCache().GetLocalToWorldTransform(s.stage.GetPrimAtPath("/Packing/table1"))
        guard=DriverInsertion(s,arms[0],support,np.array(table).T)
        s.driver_insertion=guard
        try:
            for _ in _place(s,name,arms,destination,support):
                guard.stable(s)
                yield
            guard.stable(s)
        finally:
            s.driver_insertion=None
    elif arms[0].i==2 and "bore" in CFG["objects"][kind(name)] and support not in CFG["cartons"]:
        from stack_motion import observe_ring
        yield from observe_ring(s,arms[0],name,support,_place(s,name,arms,destination,support))
    else:
        yield from _place(s,name,arms,destination,support)


def above_handoff(scene,arm,name,target):
    # Compare IK branches over the whole joint interpolation. A redundant
    # Panda solution can reach the endpoint but swing the gripped rim down.
    chain=arm.chain
    start=np.array([arm.rig.read()[n] for n in chain.names])
    base=arm.base_pose()
    load=np.vstack([v for v,_ in model(kind(name))])
    offset=np.linalg.inv(scene.offset[name][0])
    def cloud(tcp):
        frame=tcp@offset
        return load@frame[:3,:3].T+frame[:3,3]
    floor=min(cloud(base@chain.fk(start))[:,2].min(),cloud(target)[:,2].min())
    boxes=[]
    for box in CFG["cartons"]:
        if scene.location[box]!="table1": continue
        frame=scene.pose("/Packing/"+box)
        corners=np.vstack([v for v,_ in model("carton")])@frame[:3,:3].T+frame[:3,3]
        boxes.append((corners.min(axis=0),corners.max(axis=0)))
    def clear(goal):
        step=goal-start
        for u in np.linspace(0.,1.,max(2,1+math.ceil(np.abs(step).sum()/.045))):
            vertices=cloud(base@chain.fk(start+step*u))
            lo,hi=vertices.min(axis=0),vertices.max(axis=0)
            if lo[2]<floor-.002: return False
            if any(np.all(hi>=low-.002) and np.all(lo<=high+.002) for low,high in boxes): return False
        return True
    joints=yield from arm.solve(target,accept=clear)
    yield from motion(scene,[(arm,joints)])


def _place(s,name,arms,destination,support):
    if kind(name)=="carton" or arms[0].i==0 and kind(name)=="cable":
        s.rigs[arms[0].i].park(True)
    handoff=(arms[0].i==0 and support=="table1")
    carton=next((box for box,cfg in CFG["cartons"].items() if name in cfg["slots"]),None)
    ring_slot=arms[0].i==2 and carton is not None
    solid_slot=ring_slot and kind(name) in ("little_box","driver","camera")
    stacked=ring_slot and CFG["cartons"][carton].get("stacked_on",{}).get(name)==support
    if ring_slot:
        box_pose=s.pose("/Packing/"+carton)
        xy=CFG["cartons"][carton]["slots"][name]
        # Keep each real pad clear of the folded handles and the other roll.
        rim=s.offset[name][0][:2,3]
        if "bore" in CFG["objects"][kind(name)]:
            azimuth=math.atan2(-xy[1],-xy[0])
            if kind(name)=="tape_2":
                # The outer pad is wider than the gap between adjacent rings.
                # Use the free quadrant of the same circular rim instead.
                azimuth=math.radians(-134.)
            yaw=azimuth-math.atan2(rim[1],rim[0])
            destination=destination.copy()
            destination[:3,:3]=box_pose[:3,:3]@Rotation.from_euler("z",yaw).as_matrix()
    fixed_destination=destination
    if stacked:
        from stack_support import stack_target
        destination=stack_target(s,name,support,fixed_destination)
    def seated():
        measured=s.pose("/Packing/"+name)
        delta=measured[:3,3]-destination[:3,3]
        rotation=Rotation.from_matrix(destination[:3,:3].T@measured[:3,:3]).as_rotvec()
        aligned=np.linalg.norm(rotation)<.09
        if not aligned: return False
        # Let the released object settle on the handoff surface before finger pressure moves the skid base.
        if handoff and np.linalg.norm(delta[:2])<.007 and .001<delta[2]<.016:
            return True
        return s.touched(name,support) and np.linalg.norm(delta[:2])<.012 and abs(delta[2])<.009
    at=destination.copy()
    at[2,3]+=.010 if handoff else .003
    goals=[at@offset for offset in s.offset[name]]
    clearance=(.055 if len(arms)==1 else .085) if arms[0].i==1 else .12 if arms[0].i==0 else .15
    if arms[0].i==1 and support=="table1" and kind(name)=="cable":
        clearance=.110
    s.log(arms[0].i,"PREPLACE "+name)
    if handoff:
        for height in (.12,.095,.075,.060):
            try: yield from arms[0].solve(lifted(goals,height)[0])
            except ValueError: continue
            clearance=height
            break
        else: raise ValueError(name+" 긴 면 인계 슬롯 상공 도달 불가")
        if clearance<.12:
            # Align outside the long edge first, then extend over this object's own clear slot.
            outside=lifted(goals,.12)
            outside[0][0,3]=max(outside[0][0,3],CFG["tables"]["table1"][0]+CFG["table_size"][1]/2+.08)
            yield from above_handoff(s,arms[0],name,outside[0])
        yield from above_handoff(s,arms[0],name,lifted(goals,clearance)[0])
    else:
        yield from to(s,arms,lifted(goals,clearance))
    s.log(arms[0].i,"LOWER "+name)
    if arms[0].i==2 and carton is not None:
        # Align the measured object above the folded handles, then descend vertically.
        # With joint-space interpolation a ring can catch the corner of a handle at rim height.
        pad_bias=np.zeros(2)
        for height in (.143,.123,.100,.074,.049,.025,.012,.008,.004,0.):
            if stacked and height < .025: break
            high=lifted(goals,height)
            ring_top=at[2,3]+height+CFG["objects"][kind(name)]["size"][2]-box_pose[2,3]
            tab=CFG.get("lifting_tab")
            if tab and name!="driver" and ring_top>=tab["grip_z"]-tab["folded_drop"]-.003:
                # Enter between the folded tabs. Translate to the slot below the tab
                # while the ring still clears the other objects on the carton floor.
                tab_edge=CFG["carton_size"][0]/2-tab["opening_depth"]-tab["rail"]
                radius=CFG["objects"][kind(name)]["size"][0]/2
                inward=max(0.,abs(xy[0])+radius+.006-tab_edge)
                high[0][:3,3]-=box_pose[:3,0]*math.copysign(inward,xy[0])
            if name=="driver":
                # Demand extra centring while above the slot; final placement is
                # still evaluated against the original measured support and goal.
                high[0][:3,3]-=box_pose[:3,1]*min(.003,max(0.,height*.06))
            desired_xy=destination[:2,3]+high[0][:2,3]-goals[0][:2,3]
            high[0][:2,3]+=pad_bias
            yield from to(s,arms,high,seated if height<=.008 else None)
            if seated(): break
            actual=s.pose("/Packing/"+name)
            if kind(name)=="tape_2" and not stacked and .012<=height<=.049:
                # Compensate measured wrist sag before floor contact, without
                # pushing a supported workpiece or changing its assigned slot.
                pad_bias=np.clip(pad_bias+.85*(desired_xy-actual[:2,3]),-.007,.007)
            xy_error=(high[0][:2,3]-goals[0][:2,3])+destination[:2,3]-actual[:2,3]
            if height>=.074 and np.linalg.norm(xy_error)>.003:
                high[0][:2,3]+=xy_error
                yield from to(s,arms,high)
    elif handoff:
        arm=arms[0]
        for height in np.linspace(clearance,0.,1+math.ceil(clearance/.020))[1:]:
            if seated(): break
            q=np.array([arm.rig.read()[n] for n in arm.chain.names])
            target=lifted(goals,height)[0]
            joints=yield from arm.solve(target,accept=lambda j: np.max(np.abs(j-q))<.35)
            yield from motion(s,[(arm,joints)],seated=seated)
    else:
        yield from to(s,arms,lifted(goals,.035),seated)
        yield from to(s,arms,goals,seated)
    # Correct residual gravity sag and skid-base motion while both grippers still support the load.
    # A pose correction is issued to the arm joints and checked on the measured rigid body.
    if stacked:
        from stack_motion import seat
        yield from seat(s,arms[0],name,support,fixed_destination)
    biased=[goal.copy() for goal in goals]
    for attempt in range(0 if stacked else 4):
        yield from s.delay(.16)
        body=s.pose("/Packing/"+name)
        delta=at[:3,3]-body[:3,3]
        turn=Rotation.from_matrix(at[:3,:3]@body[:3,:3].T)
        if seated() or (not solid_slot and np.linalg.norm(delta)<.009 and turn.magnitude()<.085):
            break
        if not solid_slot and .009<=np.linalg.norm(delta)<=.012 and turn.magnitude()<.085:
            from feedback_guard import note
            note(s,arms[0].i,"placement","verify_before_correction",item=name,error_m=float(np.linalg.norm(delta)))
            yield from s.delay(.10)
            body=s.pose("/Packing/"+name)
            delta=at[:3,3]-body[:3,3]
            turn=Rotation.from_matrix(at[:3,:3]@body[:3,:3].T)
            if seated() or (np.linalg.norm(delta)<.009 and turn.magnitude()<.085): break
        if attempt==3 or np.linalg.norm(delta)>.055 or turn.magnitude()>.35:
            contacts=sorted((body,path.rsplit("/",1)[-1]) for (body,path),t in s.recent.items()
                            if t>=s.now-.35 and ("/"+s.actor(arms[0].i)+"/" in path or body==name))
            raise ValueError(f"{name} 해제 전 실측 오차 {np.linalg.norm(delta):.4f} m, {turn.magnitude():.3f} rad, contacts={contacts}")
        from feedback_guard import note
        note(s,arms[0].i,"placement","correct_with_gripper",item=name,error_m=float(np.linalg.norm(delta)),attempt=attempt+1)
        for goal in biased:
            goal[:3,3]+=.75*delta
            if solid_slot and not s.touched(name,support):
                # Touch the measured support with the physical part before opening the pad.
                goal[2,3]-=max(at[2,3]-destination[2,3],0.)+.0015
            goal[:3,:3]=Rotation.from_rotvec(.65*turn.as_rotvec()).as_matrix()@goal[:3,:3]
        yield from to(s,arms,biased,seated)
    release_time=s.now
    last_handoff=handoff and s.table2_targets and name==s.table2_targets[-1] and CFG["handoff"].get("paired_at_table1")
    if last_handoff:
        s.handoff_hold=tuple(s.poses[0])
        s.rigs[0].park(True)
        s.m.holds[0]=s.handoff_hold
        s.handoff_stop=dict(entered_s=s.now,base_pose=s.handoff_hold,object=name,max_translation_m=0.,max_yaw_rad=0.)
    if solid_slot or stacked:
        if not stacked and not seated(): raise ValueError(name+" 슬롯 지지면 접촉 미확인 "+support)
        s.log(2,f"SLOT_SUPPORTED {name} on {support}")
    if arms[0].i==2: rq.log(s,arms[0],name,"lowered")
    for j in s.attachments.pop(name): s.stage.RemovePrim(j)
    s.owner[name]=None
    s.location[name]="release_pending"
    tab_release=kind(name)=="carton" and CFG.get("lifting_tab")
    if tab_release and arms[0].i==0:
        # The Panda pinches the top rim above the folded tab. Spreading the fingers
        # fully while both tips are still inside the slot wedges them against
        # its sidewalls. Unload the rail along the measured tool axis while
        # opening, then verify the jaw positions once the tips have cleared.
        arm=arms[0]
        release_frame=arm.tcp_world()
        for retreat,width in ((.018,.022),(.045,.032)):
            target=release_frame@matrix((0.,0.,-retreat))
            joints=yield from arm.solve(target)
            yield from motion(s,[(arm,{**joints,**arm.jaws(width)})])
    elif arms[0].i==2:
        yield from rq.release(s,arms[0],name)
    else:
        width=.028 if tab_release else .075
        yield from motion(s,[(a,a.jaws(width)) for a in arms])
    if last_handoff:
        jaw=arms[0].rig.read()
        opening=jaw["fer_finger_joint1"]+jaw["fer_finger_joint2"]
        if opening<.060: raise ValueError("Panda 인계 그리퍼 열림 미확인")
        s.handoff_stop.update(open_feedback_s=s.now,width_m=opening)
        from panda_motion import shorten_withdrawal
        yield from shorten_withdrawal(s,arms[0],name)
    elif stacked:
        from stack_motion import withdraw
        yield from withdraw(s,arms[0],name,support,fixed_destination)
    elif ring_slot:
        # Withdraw along the measured tool pose before passing over neighbouring parts.
        clear=[arm.tcp_world().copy() for arm in arms]
        for height in (.015,.045,.085,.13):
            high=lifted(clear,height)
            if name=="little_box":
                # Clear the lid along the tilted finger faces before travelling vertically.
                high[0][:2,3]-=clear[0][:2,2]*min(.033,height)
            yield from to(s,arms,high)
    else:
        yield from to(s,arms,lifted(goals,min(.13,clearance)))
    if arms[0].i==2: rq.log(s,arms[0],name,"withdrawn")
    if tab_release: yield from motion(s,[(a,a.jaws(.075)) for a in arms])
    yield from s.delay(.55)
    actual=s.pose("/Packing/"+name)
    if handoff or (kind(name)=="carton" and support=="table3"):
        from feedback_guard import supported_release
        actual=yield from supported_release(s,arms[0].i,name,destination,support,release_time)
        s.log(arms[0].i,f"SUPPORTED {name} {support} {np.round(actual[:3,3],4)}")
    if stacked: destination=fixed_destination
    if np.linalg.norm(actual[:3,3]-destination[:3,3])>.023 or Rotation.from_matrix(destination[:3,:3].T@actual[:3,:3]).magnitude()>.18:
        angular=Rotation.from_matrix(destination[:3,:3].T@actual[:3,:3]).magnitude()
        raise ValueError(f"{name} 해제 후 배치 잔차 {(actual[:3,3]-destination[:3,3]).round(4)} m, 회전 {angular:.4f} rad")
