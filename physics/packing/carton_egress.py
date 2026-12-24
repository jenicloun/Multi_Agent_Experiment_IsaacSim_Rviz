"""Keep a conflicting pickup approach clear of the other owner's loaded exit."""
import copy
import math
from functools import lru_cache
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from assets import CFG
from kinematics import matrix


def carry_position(robot):
    if not robot: return [.30,0.,.85]
    h=math.radians(CFG.get("piper_work_yaw_deg",0))
    from pose_policy import BOX_REACH, BOX_HEIGHT
    return [BOX_REACH*math.cos(h),BOX_REACH*math.sin(h),BOX_HEIGHT]


def pickup_snapshot(station,robot,carton,pickup):
    """Read PhysX poses on the control thread; the CBS worker solves the carry IK."""
    m=station.m
    rig=station.rigs[robot]
    x,y,yaw=m.jobs[station.actor(robot)]["work_poses_map"][pickup]
    z=station.pose(rig.base)[2,3]
    dock=matrix([x,y,z],Rotation.from_euler('z',yaw,degrees=True))
    box=station.pose('/Packing/'+carton)
    into_box=np.linalg.inv(box)
    contents=[]
    for item in (carton,*CFG['cartons'][carton]['slots']):
        for body,cloud in station.final_geometry.colliders('/Packing/'+item):
            local=into_box@station.pose(body)
            contents.append(cloud@local[:3,:3].T+local[:3,3])
    return dict(pickup=pickup,carton=carton,dock=dock,box=box,contents=contents,seed=rig.arm.read(),
                chains=[arm.chain for arm in station.arms[robot]],
                colliders=station.final_geometry.colliders(rig.root),
                description=m.run/'robot_models'/station.actor(robot)/'description.urdf')


def predicted_parts(robot,snapshot):
    from grasp_pose import frames_for
    dock,box=snapshot['dock'],snapshot['box']
    z=dock[2,3]
    into_box=np.linalg.inv(box)
    carry=np.linalg.inv(dock)@box
    carry[:3,3]=carry_position(robot)
    pos=snapshot['seed'].copy()
    handles=frames_for(snapshot['carton'],box,robot)
    for chain,handle in zip(snapshot['chains'],handles,strict=True):
        q=chain.solve(carry@into_box@handle,[pos[n] for n in chain.names])
        pos.update(zip(chain.names,q))
    parts=articulated_parts(snapshot,pos,z)
    parts.extend(cloud@carry[:3,:3].T+carry[:3,3]+[0.,0.,z] for cloud in snapshot['contents'])
    return parts


def articulated_parts(snapshot,pos,z):
    # Include the full finger stroke because the contact opening is measured
    # only after pickup. Other joints use the solved carry posture.
    desc=ET.parse(snapshot['description'])
    parents={j.find('child').get('link'):j for j in desc.findall('joint')}
    @lru_cache(maxsize=None)
    def link_transform(link,upper):
        joint=parents.get(link)
        if joint is None: return np.eye(4)
        origin=joint.find('origin');frame=np.eye(4)
        if origin is not None:
            frame=matrix(np.fromstring(origin.get('xyz','0 0 0'),sep=' '),
                         Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')))
        axis=joint.find('axis');kind=joint.get('type')
        if axis is not None:
            axis=np.fromstring(axis.get('xyz'),sep=' ')
            if kind=='prismatic': frame=frame@matrix(axis*float(joint.find('limit').get('upper' if upper else 'lower')))
            elif kind in ('revolute','continuous'): frame=frame@matrix(rot=Rotation.from_rotvec(axis*pos.get(joint.get('name'),0.)))
        return link_transform(joint.find('parent').get('link'),upper)@frame
    def vertices(tf,cloud):return cloud@tf[:3,:3].T+tf[:3,3]+[0.,0.,z]
    parts=[]
    for body,cloud in snapshot['colliders']:
        link=body.rsplit('/',1)[-1]
        a,b=link_transform(link,False),link_transform(link,True)
        points=vertices(a,cloud)
        if not np.array_equal(a,b):points=np.vstack((points,vertices(b,cloud)))
        parts.append(points)
    return parts


def forecast_mission(m,lead,parts,load):
    """Isolate hypothetical arm poses and loads from the current physics tick."""
    sim=copy.copy(m);env=sim.envelopes=copy.copy(m.envelopes);env.m=sim
    env.set_travel_load(lead,load)
    for name in ('cargo','loaded_hulls','transit_hulls','table_sections','terminal_shapes'):
        setattr(env,name,copy.copy(getattr(env,name)))
    sim.navigation_parts=dict(m.navigation_parts)
    sim.navigation_parts[lead]=parts
    full=np.vstack(parts)[:,:2]
    low=np.vstack([v[:,:2] for v in parts if v[:,2].min()<=CFG["table_size"][2]+.035])
    cargo=tuple([*full.min(0),*full.max(0),*low.min(0),*low.max(0)])
    env.cargo[lead]=cargo;env.register_transit_geometry(lead,cargo,full,complete=True)
    env.register_low_geometry(lead,cargo,low);env.table_sections[lead,cargo]=env.tables.sections(parts)
    env.terminal_shapes.pop(lead,None)
    sim.clear_for=env.clear;sim.packing_step=env.step
    return sim


def viable_frontier(m,lag,blocks,requested):
    """Test progress after the other owner loads, within the same fixed approach."""
    from swept_schedule import build_blocks,broad_matrix,clash_matrix,reserve
    lead=1-lag
    forecasts=getattr(m,'carton_egress',{})
    if not requested[lag] or requested[lag][-1] not in ('pickup_box2','husky_pickup_box1'): return None
    info=forecasts.get(lead)
    if not info: return None
    if requested[lead] and requested[lead][-1]!=info['pickup']:return None
    def hold(reason):
        return (lambda length: length==0),dict(carrier=lead,pickup=info['pickup'],await_measured_load=reason)
    if info.get('unavailable'):return hold(info['unavailable'])
    try: parts=predicted_parts(lead,info)
    except ValueError as exc:return hold(str(exc))
    sim=forecast_mission(m,lead,parts,info['carton'])
    env=sim.envelopes
    final=('husky_final','jackal_final')[lead]
    pair=blocks.copy()
    try:pair[lead]=build_blocks(sim,lead,blocks[lead][-1].poses[-1],[final])
    except ValueError as exc:return hold(str(exc))
    broad=broad_matrix(sim,pair);moving=(1,0) if lead==0 else (0,1)
    # Once every future lead sweep is outside the other owner's entire pickup
    # corridor it may keep moving independently. The next grant remeasures it.
    near=np.flatnonzero(np.any(broad[1,1],axis=lag)|np.any(broad[moving],axis=lag))
    evidence=dict(carrier=lead,carton=info['carton'],pickup=info['pickup'],final=final,travel_axle_m=env.pivots[lead],
                  shape='measured box and contents, carry IK and full gripper stroke',approach_conflict_blocks=0)
    if not len(near):return (lambda length: True),evidence
    pair[lead]=pair[lead][:int(near[-1])+2]
    evidence['approach_conflict_blocks']=len(pair[lead])
    matrix=clash_matrix(sim,pair)
    def viable(length):
        suffix=pair.copy();suffix[lag]=pair[lag][length:]
        cut={adv:(table[length:,:] if lag==0 else table[:,length:]) for adv,table in matrix.items()}
        if cut[0,0][0,0]:return False
        try: reserve(sim,suffix,cut)
        except ValueError:return False
        return True
    return viable,evidence
