"""Bound local retries by measured state, preserving the original acceptance tests."""
import json
import math

import numpy as np
from scipy.spatial.transform import Rotation


def note(s,i,category,action,**fields):
    row=dict(t=s.now,actor=s.actor(i),category=category,action=action,**fields)
    with (s.m.run/"feedback_warnings.jsonl").open("a") as f:
        print(json.dumps(row,ensure_ascii=False,default=float),file=f)


def held_excursion(s,i,proof,drift,yaw,joint=0.):
    key="excursion_started_s"
    if key not in proof:
        note(s,i,"joint" if joint>.045 else "position","verify_parked",drift_m=drift,yaw_rad=yaw,joint_rad=joint)
        proof[key]=s.now
    # The brake remains engaged. Never drive back into a nominal wait pose.
    if (i not in s.m.holds or any(s.last_cmd[i]) or s.unsafe or drift>.013 or yaw>.04 or
            joint>.050 or s.now-proof[key]>.12):
        raise ValueError(f"{s.actor(i)} 정지 자세 이탈 {drift:.4f}m {yaw:.4f}rad {joint:.4f}rad")
    proof["transients"]=proof.get("transients",0)+1


def supported_release(s,i,name,destination,support,release_time):
    """An overshoot may settle. Neither drift nor a missing contact is waived."""
    path="/Packing/"+name
    previous=s.pose(path)
    limit=.0015 if support=="table1" else .002
    for k in range(4):
        yield from s.delay(.20)
        pose=s.pose(path)
        drift=float(np.linalg.norm(pose[:3,3]-previous[:3,3]))
        dz=abs(float(pose[2,3]-destination[2,3]))
        tilt=Rotation.from_matrix(previous[:3,:3].T@pose[:3,:3]).magnitude()
        supported=any(n==name and "/Packing/"+support+"/" in body and t>=release_time
                      for (n,body),t in s.recent.items())
        if (supported and dz<=.006 and drift<=limit and tilt<=.02 and
                name not in s.attachments and s.owner[name] is None):
            if k or drift>.001 or dz>.002:
                note(s,i,"placement","supported_settled",item=name,drift_m=drift,dz_m=dz,checks=k+1)
            return pose
        if s.unsafe or dz>.012 or drift>.006 or tilt>.06: break
        note(s,i,"placement","resample_support",item=name,drift_m=drift,dz_m=dz,support=supported)
        previous=pose
    raise ValueError(f"{name} {support} 지지·안정 미확인 support={supported}, 위치 {pose[:3,3].round(4)} 변위={drift:.4f}m")


def settled_joint(s,arm,target):
    """Accept only insignificant joint residuals with measured endpoint agreement."""
    q=arm.rig.read()
    names=arm.chain.names
    if set(target)!=set(names) or s.unsafe: return False
    actual=np.array([q[n] for n in names])
    desired=np.array([target[n] for n in names])
    residual=float(np.max(np.abs(actual-desired)))
    if residual>.060: return False
    frame=arm.tcp_world()
    commanded=arm.base_pose()@arm.chain.fk(desired)
    position=math.dist(frame[:3,3],commanded[:3,3])
    angle=Rotation.from_matrix(frame[:3,:3].T@commanded[:3,:3]).magnitude()
    if position>.002 or angle>.012: return False
    note(s,arm.i,"joint","endpoint_confirmed",max_error_rad=residual,tcp_error_m=position,angle_rad=angle)
    return True
