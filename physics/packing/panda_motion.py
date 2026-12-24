"""Select short Panda transitions from the measured joints at a stopped base."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from assets import CFG,table_size
from kinematics import matrix


def configuration(arm):
    state=arm.rig.read()
    return np.asarray([state[n] for n in arm.chain.names])


def links(chain,base,q):
    tf=base
    for (origin,axis),value in zip(chain.steps,q,strict=True):
        tf=tf@origin@matrix(rot=Rotation.from_rotvec(axis*value))
        yield tf


def clear_approach(scene,arm):
    """Snapshot actual colliders. IK workers use only numeric copies."""
    chain=arm.chain
    base=arm.base_pose()
    start=configuration(arm)
    transforms=list(links(chain,base,start))
    parts=[]
    for body,cloud in scene.final_geometry.colliders(scene.rigs[0].root):
        name=body.rsplit("/",1)[-1]
        if name.startswith("fer_link") and name[8:].isdigit():
            j=int(name[8:])-1
        elif name in arm.fingers or name.startswith("fer_hand"):
            j=len(transforms)-1
        else: continue
        if j<0: continue
        relative=np.linalg.inv(transforms[j])@scene.pose(body)
        parts.append((j,cloud@relative[:3,:3].T+relative[:3,3]))
    if not parts: raise ValueError("Panda 접근 형상 미확인")
    bounds=[]
    for table,xy in CFG["tables"].items():
        length,width,z=table_size(table)
        bounds.append(([*np.subtract(xy,[width/2,length/2]),0.],[*np.add(xy,[width/2,length/2]),z]))
    for obj in scene.owner:
        if scene.location.get(obj) not in ("table1","table2","handoff"): continue
        for body,cloud in scene.final_geometry.colliders("/Packing/"+obj):
            tf=scene.pose(body)
            points=cloud@tf[:3,:3].T+tf[:3,3]
            bounds.append((points.min(0),points.max(0)))
    lo,hi=np.asarray(bounds).transpose(1,0,2)
    def clear(goal):
        delta=goal-start
        for t in np.linspace(0.,1.,max(3,1+math.ceil(np.abs(delta).sum()/.035))):
            frames=list(links(chain,base,start+t*delta))
            limit=[]
            for j,cloud in parts:
                tf=frames[j]
                world=cloud@tf[:3,:3].T+tf[:3,3]
                limit.append((world.min(0),world.max(0)))
            low,high=np.asarray(limit).transpose(1,0,2)
            if np.any(np.all((high[:,None,:]+.004>=lo)&(low[:,None,:]-.004<=hi),axis=2)):return False
        return True
    return clear


def short_pickup(scene,arm,name,frame):
    """Same pinch site and tool axis, two equivalent orders of the Panda fingers."""
    from carton_egress import carry_position
    start=configuration(arm)
    base=arm.base_pose()
    box=scene.pose("/Packing/"+name)
    carry=np.linalg.inv(base)@box
    carry[:3,3]=carry_position(0)
    clear=clear_approach(scene,arm)
    chain=arm.chain
    def solve():
        solutions=[]
        for angle in (0.,math.pi):
            grip=frame@matrix(rot=Rotation.from_euler("z",angle))
            q=start
            route=[]
            goals=[np.linalg.inv(base)@matrix([0.,0.,h])@grip for h in (.12,.035,0.,.105)]
            goals.append(carry@np.linalg.inv(box)@grip)
            try:
                for i,goal in enumerate(goals):
                    q=chain.solve(goal,q,accept=clear if i==0 else lambda p:True)
                    route.append(q)
            except ValueError: continue
            steps=np.diff([start,*route],axis=0)
            cost=float(np.linalg.norm(steps,axis=1).sum())
            solutions.append((cost,angle,grip,route[0]))
        return solutions
    scene.ik_pending.add(arm.tcp)
    try:
        future=scene.ik_pool.submit(solve)
        yield  # 같은 물리 시계에서 손잡이 접근 자세를 확인한다.
        solutions=future.result()
    finally:
        scene.ik_pending.discard(arm.tcp)
    if not solutions: raise ValueError(name+" 현 정차 위치에서 안전한 Panda 손잡이 접근 불가")
    _,angle,grip,q=min(solutions,key=lambda v:v[0])
    scene.log(0,f"SHORT_HANDLE_APPROACH {name} finger_order={round(angle/math.pi)} wrist_rad={abs(start[-1]-q[-1]):.3f} costs={[round(v[0],3) for v in solutions]}")
    return [grip],dict(zip(chain.names,q))


def approach(scene,arm,goal):
    from grasp import motion
    # A direct joint arc is preferred. If the fingers would cut across
    # the tabletop, lift only until a clear continuation exists.
    for height in (0.,.045,.090,.135):
        target=goal.copy()
        if height:
            target=arm.tcp_world()
            target[2,3]=max(target[2,3],goal[2,3])+height
        try: joints=yield from arm.solve(target,accept=clear_approach(scene,arm))
        except ValueError: continue
        yield from motion(scene,[(arm,joints)])
        if not height: return
        try: joints=yield from arm.solve(goal,accept=clear_approach(scene,arm))
        except ValueError: continue
        yield from motion(scene,[(arm,joints)])
        return
    raise ValueError("Panda 물체 상공까지 충돌 없는 접근 실패")


def shorten_withdrawal(scene,arm,item):
    """Clear the released ring with the actual open fingertips, not a home move."""
    from grasp import motion
    top=scene.pose("/Packing/"+item)[2,3]+CFG["objects"]["tape_2"]["size"][2]
    bottom=min(float((v@scene.pose(body)[:3,:3].T+scene.pose(body)[:3,3])[:,2].min())
               for body,v in scene.final_geometry.colliders(scene.rigs[0].root) if body.rsplit("/",1)[-1] in arm.fingers)
    goal=arm.tcp_world()
    goal[2,3]+=max(0.,top-bottom+.045)
    start=configuration(arm)
    joints=yield from arm.solve(goal,accept=lambda q: np.max(abs(q-start))<.5)
    yield from motion(scene,[(arm,joints)])


def clear_for_sorter(scene,arm,item):
    from footprint import PEER_PADDING_M
    from packing_layout import ARM_WORKSPACE_PAD
    from grasp import motion
    # At a late box, withdraw towards the chassis only until the last
    # handoff and the UR5e's guarded approach clear the parked fingertips.
    handoff=scene.pose("/Packing/"+item)
    tcp=arm.tcp_world()
    x=handoff[0,3]+ARM_WORKSPACE_PAD+PEER_PADDING_M+.010
    for advance in np.arange(.04,.40,.04):
        target=tcp.copy()
        target[0,3]+=advance
        if target[0,3]<x: continue
        try: joints=yield from arm.solve(target,accept=clear_approach(scene,arm))
        except ValueError: continue
        yield from motion(scene,[(arm,joints)])
        region=scene.region(2,[handoff])
        scene.capture_box_wait(0)
        if scene.m.envelopes.station_clear(0,scene.poses[0],scene.poses[0],region,tabletop=True):
            scene.log(0,f"HOLD_ARM_CLEAR {item} withdrawal_m={advance:.3f}")
            return
    raise ValueError("Husky 정차 위치에서 분류 팔의 접근 여유 부족")
