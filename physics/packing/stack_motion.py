"""Use measured support and the loaded wrist setpoint for two-finger stacking."""
import json
import math
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from assets import CFG, kind, model
from stack_support import ring_bearing, camera_geometry
from stack_support import CONTACT_OFFSET, SETTLED_ANGLE, bearing, compensate_touch, stack_seated, stack_target


def observe_ring(scene, arm, item, support, moves):
    """Observe both bodies and the commanded vs measured pad while stacking."""
    with (scene.m.run/"tape_stack_feedback.jsonl").open("a") as log:
        for _ in moves:
            cmd=np.array([arm.rig.target[n] for n in arm.chain.names])
            wrist=arm.base_pose()@arm.chain.fk(cmd)
            part=scene.pose("/Packing/"+item)
            below=scene.pose("/Packing/"+support)
            print(json.dumps(dict(t=scene.now,item=item,support=support,
                held=item in scene.attachments,upper=part.tolist(),lower=below.tolist(),
                goal=wrist[:3,3].tolist(),tcp=arm.tcp_world()[:3,3].tolist(),
                support_touch=_contact(scene,item,support),pad_touch=any(scene.touched(item,n) for n in arm.fingers),
                neighbor=_adjacent_contact(scene,item,support))),file=log)
            yield


def _contact(scene, item, other):
    prefix = "/Packing/" + other + "/"
    return any(name == item and path.startswith(prefix) and scene.now - when < .075
               for (name, path), when in scene.recent.items())


def _adjacent_contact(scene, item, support):
    return next((other for other in scene.owner if other not in (item, support)
                 and _contact(scene, item, other)), None)


def _settle(scene,item,support,target):
    """Wait for a settled observation window, including load transfer after first touch."""
    start=scene.now
    samples=deque([(start,scene.pose("/Packing/"+item))])
    while True:
        yield
        frame=scene.pose("/Packing/"+item)
        samples.append((scene.now,frame))
        while len(samples)>1 and samples[1][0]<=scene.now-.12:
            samples.popleft()
        if scene.now-samples[0][0]<.12: continue
        first=samples[0][1]
        drift=max(float(np.linalg.norm(p[:3,3]-first[:3,3])) for _,p in samples)
        tilt=max(Rotation.from_matrix(first[:3,:3].T@p[:3,:3]).magnitude() for _,p in samples)
        other=_adjacent_contact(scene,item,support)
        stable=drift<.0015 and tilt<SETTLED_ANGLE
        if other or stable and stack_seated(scene,item,support,target,tilt) or scene.now-start>=1.0:
            return frame,drift,tilt,other


def command_pose(arm):
    q=[arm.rig.target[n] for n in arm.chain.names]
    return arm.base_pose()@arm.chain.fk(q)


def vertical_step(scene,arm,goal,stop=None):
    from grasp import motion
    # Keep the existing effort against gravity across all small increments.
    joints=yield from arm.solve(goal)
    yield from motion(scene,[(arm,joints)],seated=stop,retain_target=True)


def lower_ring(scene,arm,item,support,desired):
    """Level the actual rim above contact, then close the measured air gap.

    A PhysX contact offset is not a load-bearing surface. Releasing at
    first detection lets a tilted annulus drop and drive the lower one sideways.
    """
    from feedback_guard import note
    top=scene.pose("/Packing/"+item)
    bottom=scene.pose("/Packing/"+support)
    # Correct only the two normal components in free space. Keep the slot
    # azimuth and rotate about the object's centre, not the offset pad.
    axis=np.cross(top[:3,2],bottom[:3,2])
    if np.linalg.norm(axis)>.001:
        if np.linalg.norm(axis)>.09: raise ValueError(item+" 하강 전 기울기 과다")
        rotation=Rotation.from_rotvec(axis).as_matrix()
        cmd=command_pose(arm)
        cmd[:3,:3]=rotation@cmd[:3,:3]
        cmd[:3,3]+=(rotation-np.eye(3))@(arm.tcp_world()[:3,3]-top[:3,3])
        yield from vertical_step(scene,arm,cmd)
    radius=CFG["objects"][kind(item)]["size"][0]/2
    height=CFG["objects"][kind(support)]["size"][2]
    for clearance in (.005,.0015,.00032,.00032):
        if _adjacent_contact(scene,item,support): return
        top=scene.pose("/Packing/"+item)
        bottom=scene.pose("/Packing/"+support)
        normal=bottom[:3,2]
        gap=float((top[:3,3]-bottom[:3,3])@normal-height)
        slope=float(np.linalg.norm(np.cross(top[:3,2],normal)))
        edge=gap-radius*slope
        if edge<=.00055: break
        if np.linalg.norm(top[:2,3]-desired[:2,3])>.003: return
        goal=command_pose(arm)
        goal[2,3]-=max(0.,edge-clearance)/normal[2]
        if edge>clearance:
            yield from vertical_step(scene,arm,goal)
            yield from scene.delay(.10)
    note(scene,2,"placement","ring_height_feedback",item=item,edge_gap_m=edge,centre_gap_m=gap,tilt_rad=slope)


def seat(scene, arm, item, support, fixed_target):
    """Correct planar drift above contact. A bad first touch gets a vertical lift before realignment."""
    from grasp import to

    if _contact(scene, item, support) or _adjacent_contact(scene, item, support):
        target = arm.tcp_world()
        target[2, 3] += .015
        yield from to(scene, [arm], [target])
    ring="bore" in CFG["objects"][kind(item)]
    def support_patch(upper,lower,measured=False):
        if ring: return ring_bearing(upper,lower,item,support)
        return bearing(upper,lower,SETTLED_ANGLE,measured_margin=measured)
    aim_offset=np.zeros(2)
    for attempt in range(3):
        desired = stack_target(scene, item, support, fixed_target)
        above = desired.copy()
        above[:2,3] += aim_offset
        above[2, 3] += .012
        # A repeated Cartesian goal produces the same gravity-loaded joint
        # solution. Correct its measured residual at the wrist before descent.
        bias=np.zeros(3)
        evidence=[]
        for _ in range(8):
            actual=scene.pose("/Packing/"+item)
            residual=above[:3,3]-actual[:3,3]
            supported=support_patch(actual,scene.pose("/Packing/"+support))
            evidence.append(dict(xyz=actual[:3,3].tolist(),error_m=residual.tolist(),bearing=bool(supported)))
            if np.linalg.norm(residual[:2])<.0015 and abs(residual[2])<.003 and supported:
                break
            goal=above.copy()
            # Clear any measured contact vertically before a lateral correction.
            if _contact(scene,item,support) or _adjacent_contact(scene,item,support):
                goal[:2,3]=actual[:2,3]
            tcp=goal@np.linalg.solve(actual,arm.tcp_world())
            tcp[:3,3]+=bias
            yield from to(scene,[arm],[tcp])
            correction=goal[:3,3]-scene.pose("/Packing/"+item)[:3,3]
            bias+=.8*correction
            if np.linalg.norm(bias)>.025: break
        else:
            supported=None
        if not evidence or not (np.linalg.norm(residual[:2])<.0015 and abs(residual[2])<.003 and supported):
            scene.log(2,f"STACK_ALIGNMENT {item} {evidence}")
            raise ValueError(f"{item} 하강 전 실측 정렬 실패 {residual.round(5).tolist()}")
        def contact():
            return _contact(scene, item, support) or _adjacent_contact(scene, item, support) is not None

        # Advance only along world Z near the support so the pad cannot shear a loaded contact.
        descent_start=scene.now
        if ring:
            yield from lower_ring(scene,arm,item,support,desired)
        else:
            # The longer 2F-85 deflects the UR wrist under load. Resetting the
            # target to the deflected measurement at each step shifts the camera
            # across the driver. Keep the load compensation, align in free space
            # and descend along world Z.
            for clearance in (.006, .002, .00035, 0., -.0015):
                if contact(): break
                actual=scene.pose("/Packing/"+item)
                target=command_pose(arm)
                gap=actual[2,3]-desired[2,3]
                if gap<=clearance: continue
                if gap>4*CONTACT_OFFSET and clearance>=.006:
                    target[:2,3]+=above[:2,3]-actual[:2,3]
                target[2,3]+=clearance-gap
                yield from vertical_step(scene,arm,target,contact)
                yield from scene.delay(.08)
        settle_start=scene.now
        after,drift,tilt,other=yield from _settle(scene,item,support,fixed_target)
        touched=_contact(scene,item,support)
        # Keep the physical contact allowance and use the angular excursion
        # actually measured since first touch to check the projected CoM.
        seated=stack_seated(scene,item,support,fixed_target,tilt)
        footprint=support_patch(after,scene.pose("/Packing/"+support),True)
        if ring and footprint:
            # Verify the two real faces before detaching, including any remaining tilt.
            above_face=after[2,3]-footprint[1]
            edge_delta=math.sin(footprint[2])*CFG["objects"][kind(item)]["size"][0]/2
            seated=bool(seated and above_face+edge_delta<.001 and above_face-edge_delta>-.0008)
        prefix="/Packing/"+support+"/"
        stamp=max((when for (name,path),when in scene.recent.items()
                   if name==item and path.startswith(prefix)),default=None)
        # Resting PhysX pairs may stop publishing after first touch. Accept
        # that observation only while the measured pose stays on the face.
        held_contact=stamp is not None and stamp>=descent_start and (ring or stamp>=settle_start-.075)
        record=dict(time_s=scene.now,attempt=attempt+1,object=item,support=support,
                    settle_duration_s=scene.now-settle_start,
                    measured=after.tolist(),goal=desired.tolist(),aim_offset_m=aim_offset.tolist(),
                    drift_m=float(drift),tilt_rad=float(tilt),bearing=footprint,seated=seated,
                    support_contact_age_s=None if stamp is None else scene.now-stamp,other_contact=other)
        with (scene.m.run/"stack_touchdown.jsonl").open("a") as stream:
            print(json.dumps(record),file=stream)
        # Keep spare support while the fingertips unload. A narrow touchdown
        # goes through the existing vertical retry before release.
        reserve=1.5*CONTACT_OFFSET+camera_geometry()[2][2]*math.sin(SETTLED_ANGLE) if not ring else 0.
        if ((touched or held_contact) and not other and drift < .0015 and tilt < SETTLED_ANGLE and seated
                and (ring or footprint and footprint[0]>=reserve)):
            scene.log(2, f"STACK_STABLE {item} on {support} drift={drift:.5f} angle={tilt:.5f}")
            return
        if attempt < 2:
            if stamp is not None and scene.now-stamp<.30 and not other:
                if ring:
                    correction=desired[:2,3]-after[:2,3]
                    aim_offset=np.clip(aim_offset+correction,-CONTACT_OFFSET,CONTACT_OFFSET)
                else:
                    aim_offset=compensate_touch(scene,support,desired,after,aim_offset)
            # Leave the actual face vertically before changing horizontal alignment.
            target = arm.tcp_world()
            target[2, 3] += .015
            yield from to(scene, [arm], [target])
    raise ValueError(f"{item} 적층 지지·무부하 안정 미확인 {support}")


def withdraw(scene, arm, item, support, fixed_target):
    from grasp import lifted, to
    from pxr import UsdGeom

    ring="bore" in CFG["objects"][kind(item)]
    origin = command_pose(arm) if ring else arm.tcp_world()
    from robotiq_motion import clearance
    vertices = np.vstack([v for v, _ in model(kind(item))])
    def pad_clearance():
        return clearance(arm,item,scene,vertices)
    clear_logged=False
    for dz in (.004, .010, .018, .045, .085, .13):
        initial=scene.pose("/Packing/"+item)
        tilt=0.
        high=lifted([origin],dz)
        motion=vertical_step(scene,arm,high[0]) if ring else to(scene,[arm],high)
        for _ in motion:
            current=scene.pose("/Packing/"+item)
            tilt=max(tilt,Rotation.from_matrix(initial[:3,:3].T@current[:3,:3]).magnitude())
            yield
        actual = scene.pose("/Packing/" + item)
        tilt=max(tilt,Rotation.from_matrix(initial[:3,:3].T@actual[:3,:3]).magnitude())
        if not stack_seated(scene,item,support,fixed_target,tilt):
            actual,drift,tilt,other=yield from _settle(scene,item,support,fixed_target)
            if other or drift>=.0015 or not stack_seated(scene,item,support,fixed_target,tilt):
                raise ValueError(f"{item} 해제 후 중력 지지 미확인 drift={drift:.5f}, tilt={tilt:.5f}")
        if _adjacent_contact(scene, item, support):
            raise ValueError(f"{item} 해제 후 받침 또는 인접 물체 피드백 이탈")
        gap=pad_clearance()
        if not clear_logged and gap>2*CONTACT_OFFSET and not any(scene.touched(item,n) for n in arm.fingers):
            scene.log(2,f"STACK_FINGERS_CLEAR {item} clearance={gap:.5f}m")
            clear_logged=True
    # The contact reporter retains the previous 0.30s. Finish the physical
    # retreat and observe the pad at rest instead of failing at an intermediate
    # command height while an earlier contact is still in the reporter.
    yield from scene.delay(.32)
    gap=pad_clearance()
    if gap<=2*CONTACT_OFFSET or any(scene.touched(item,n) for n in arm.fingers):
        raise ValueError(f"{item} 적층 해제 뒤 2F-85 양손가락 이격 미확인 {gap:.4f} m")
    if not clear_logged: scene.log(2,f"STACK_FINGERS_CLEAR {item} clearance={gap:.5f}m")
    actual,drift,tilt,other=yield from _settle(scene,item,support,fixed_target)
    if other or drift>=.0015 or not stack_seated(scene,item,support,fixed_target,tilt):
        raise ValueError(f"{item} 패드 이격 뒤 중력 지지 미확인 drift={drift:.5f}, tilt={tilt:.5f}")
