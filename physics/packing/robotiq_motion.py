"""Physical two-sided pinch poses. Object bottoms are the origin of each packing solid."""
import math,json,time
import numpy as np
from scipy.spatial.transform import Rotation
from assets import CFG,kind
from kinematics import matrix
from robotiq import angle,gap,tip,TOOL,OPEN,MOTOR
DOWN=Rotation.from_euler("x",math.pi)
def width(name):
    cfg=CFG["objects"][kind(name)]
    if "bore" in cfg: return (cfg["size"][0]-cfg["bore"])/2
    return {"little_box":.06859,"camera":.059,"driver":.02475}[name]
def pinch(name,obj):
    spec=CFG["objects"][kind(name)]
    h=spec["size"][2]
    w=width(name)
    dz=tip(angle(w))-TOOL
    if "bore" in spec:
        radius=(spec["size"][0]+spec["bore"])*.25
        # One pad reaches through the bore and one stays outside the radial band.
        toward=np.array(CFG["ur_base"][:2])-obj[:2,3]
        yaw=math.atan2(toward[1],toward[0]) if kind(name)=="tape_2" else 0.
        return matrix(obj[:3,3]+[radius*math.cos(yaw),radius*math.sin(yaw),h-.021+dz],Rotation.from_euler("z",yaw+math.pi/2)*DOWN)
    # The 13-degree approach places opposite pads at different heights.
    # Balance the thin lid and lower corner in the measured box frame.
    xy={"little_box":(0.,-.0011),"camera":(-.0142,.0006),"driver":(-.023,.00155)}[name]
    bottom={"little_box":h-.017,"driver":.0062,"camera":.0065}[name]
    orient=DOWN if name=="little_box" else Rotation.from_euler("z",math.pi)*DOWN
    if name=="little_box":
        # Lean the knuckle housing away from the inboard folded handle.
        orient=Rotation.from_euler("x",13.,degrees=True)*orient
    target=obj@matrix([*xy,bottom+dz],orient)
    if name=="driver":
        # Tool orientation relative to the measured flat, checked against carton, first part and table.
        target[:3,:3]=obj[:3,:3]@(Rotation.from_euler("x",-8.,degrees=True)*Rotation.from_euler("y",1.,degrees=True)*orient).as_matrix()
    return target

def high_pose(name,frame,rise):
    # Keep the fingers vertical near the table. Move the wrist inward at the
    # top of the reach envelope, after the part has cleared the worktop.
    target=frame.copy()
    target[2,3]+=rise
    if name=="driver" or kind(name)=="tape_2":
        back=np.array(CFG["ur_base"][:2])-frame[:2,3]
        target[:2,3]+=max(0.,rise-.032)*.56*back/np.linalg.norm(back)
    return target
def log(scene,arm,name,phase,**extra):
    q=arm.rig.read()
    pose=scene.pose("/Packing/"+name)
    with (scene.m.run/"robotiq_events.jsonl").open("a") as out:
        print(json.dumps(dict(t=scene.now,wall_ns=time.time_ns(),item=name,phase=phase,q=q,
              gap=gap(q[MOTOR]),tcp=arm.tcp_world().tolist(),object=pose.tolist(),
              contacts={n:scene.touched(name,n) for n in arm.fingers},assist=name in scene.attachments,**extra)),file=out)
def open_before(scene,arm,name):
    from grasp import motion
    desired=min(OPEN,width(name)+.017)
    yield from motion(scene,[(arm,arm.jaws(desired))])
    yield from scene.delay(.10)
    opening=gap(arm.rig.read()[MOTOR])
    log(scene,arm,name,"open",desired=desired)
    if opening<width(name)+.007: raise ValueError(f"{name} 2F-85 접근 시 개방폭 부족 {opening:.4f}")
def align(scene,arm,name,target):
    from grasp import to
    # Remove the measured gravity bias before entering the narrow gap.
    cmd=target.copy()
    for z in (.034,.010,0.):
        step=cmd.copy()
        step[2,3]+=z
        yield from to(scene,[arm],[step])
        yield from scene.delay(.09)
        err=target[:3,3]+np.array([0.,0.,z])-arm.tcp_world()[:3,3]
        if np.linalg.norm(err)>.024: raise ValueError(f"{name} 2F-85 접근 편차 {err}")
        cmd[:3,3]+=err
    if np.linalg.norm(err)>.0015: yield from to(scene,[arm],[cmd])
    log(scene,arm,name,"straddle")
def close(scene,arm,name):
    from grasp import motion
    w=width(name)
    if name in ("driver","camera"):
        # Centre the pads at the handoff object's measured flats, including the
        # camera's side button. Avoid turning it by squeezing past first contact.
        initial=scene.pose("/Packing/"+name)
        def contacted():
            current=scene.pose("/Packing/"+name)
            inverse=np.linalg.inv(initial)
            pads=[(inverse@scene.pose("/World/ur5e/"+n)@np.array([0,-s*.02421,.046,1.]))[:3].tolist()
                  for s,n in zip((-1,1),arm.fingers)]
            hits=[scene.touched(name,n) for n in arm.fingers]
            with (scene.m.run/"pinch_feedback.jsonl").open("a") as out:
                print(json.dumps(dict(t=scene.now,item=name,q=arm.rig.read()[MOTOR],pads=pads,contact=hits,
                                      delta=(inverse@current).tolist())),file=out)
            return all(hits)
        yield from motion(scene,[(arm,arm.jaws(w+.004))],True,seated=contacted)
        if not contacted():
            yield from motion(scene,[(arm,arm.jaws(w-.0025))],True,seated=contacted)
        current=scene.pose("/Packing/"+name)
        drift=np.linalg.norm(current[:3,3]-initial[:3,3])
        turn=Rotation.from_matrix(initial[:3,:3].T@current[:3,:3]).magnitude()
        if drift>.005 or turn>.15: raise ValueError(f"{name} 파지 중 미끄러짐 {drift:.4f} m, 회전 {turn:.4f} rad")
    elif name=="little_box":
        # The projected span between the two contact corners, including the
        # tucked lid, exceeds the width of the side faces at this angle.
        yield from motion(scene,[(arm,arm.jaws(.073))],True)
        yield from scene.delay(.12)
    else:
        yield from motion(scene,[(arm,arm.jaws(w-.0025))],True)
        yield from scene.delay(.12)
    measured=arm.rig.read()
    actual=gap(measured[MOTOR])
    log(scene,arm,name,"close",nominal=w)
    if abs(actual-w)>.005: raise ValueError(f"{name} 2F-85 파지 폭 {actual:.4f} 목표 {w:.4f}")
    # Keep light preload during the contact-assisted transport.
    arm.rig.target.update(arm.jaws(max(.003,actual-.0007)))
    arm.rig.apply()
def release(scene,arm,name):
    from grasp import motion
    before=gap(arm.rig.read()[MOTOR])
    desired=OPEN if name=="little_box" else min(OPEN,before+.009)
    yield from motion(scene,[(arm,arm.jaws(desired))])
    yield from scene.delay(.08)
    opened=gap(arm.rig.read()[MOTOR])
    log(scene,arm,name,"release",before=before)
    if opened<before+.004: raise ValueError(f"{name} 2F-85 개방 미확인 {opened:.4f}")
def clearance(arm,item,scene,vertices):
    low=min(scene.pose("/World/ur5e/"+finger)[2,3]+(np.array([[0,-sgn*.02421,.05033],[0,-sgn*.020,.05033]])@scene.pose("/World/ur5e/"+finger)[2,:3]).min() for sgn,finger in zip((-1,1),arm.fingers))
    actual=scene.pose("/Packing/"+item)
    return float(low-(vertices@actual[2,:3]+actual[2,3]).max())
