"""Build Jackal's first live CBS corridor before the two grippers start to work."""
import time

import numpy as np

from assets import CFG,EXACT
from carton_egress import articulated_parts,forecast_mission
from grasp_pose import frames_for
from map_release import atomic
from swept_schedule import Block,build_blocks,reserve


def carry_joints(arm):
    from pose_policy import folded
    return folded(arm)


def predicted_load(scene):
    rig=scene.rigs[1]
    pos=rig.arm.read().copy()
    z=scene.pose(rig.base)[2,3]
    loads=[]
    batch=CFG["handoff"]["jackal_batches"][0]
    for arm,name in zip(scene.arms[1],batch,strict=True):
        pos.update(carry_joints(arm))
        if not name: continue
        obj=scene.pose('/Packing/'+name)
        gripper=frames_for(name,obj,1)[0]
        carried=arm.chain.fk([pos[n] for n in arm.chain.names])@np.linalg.inv(gripper)
        for body,points in scene.final_geometry.colliders('/Packing/'+name):
            body_tf=carried@scene.pose(body)
            loads.append(points@body_tf[:3,:3].T+body_tf[:3,3]+[0.,0.,z])
    snapshot=dict(colliders=scene.final_geometry.colliders(rig.root),
                  description=scene.m.model_dir/'jackal_piper'/'description.urdf')
    return forecast_mission(scene.m,1,articulated_parts(snapshot,pos,z)+loads,batch)


def prepare(scene):
    start=time.monotonic()
    for i in range(2): scene.measure_travel_shape(i,None,i==0)
    sim=predicted_load(scene)
    sim.holds=dict(scene.m.holds)
    sim.holds.pop(1,None)
    p,q=scene.poses
    cell=tuple(map(int,sim.navigation_grid.indices(p[:2])))
    route=build_blocks(sim,1,q,["jackal_direct"])
    blocks=[[Block(np.asarray([p,p]),0,.032,0.,cells=(cell,))],route]
    schedule,gates,nodes=reserve(sim,blocks)
    # Do not issue the nominal times. On pickup the measured load, both
    # starts and occupied workspaces will be checked before a fresh grant.
    scene.core.preview=blocks
    scene.core.preview_booking=None
    from vertex_route import vertices
    path=vertices(route)
    if len(path)<2 or route[-1].arrival!="jackal_direct":
        raise ValueError("Jackal 최초 인계 경로 미확정")
    atomic(scene.m.run/"initial_forecast.json",dict(sim_s=scene.now,run=scene.m.run.name,
           phase=scene.phase,frame="map",path=path,poses=scene.poses,
           predicted_cargo=sim.envelopes.cargo[1],requires_measured_rebooking=True,
           schedule=schedule,gates=gates,nodes=nodes,
           trajectory=[dict(poses=b.poses.tolist(),reference=b.reference,tracking_m=b.tracking,
                            cells=[[int(x),int(y)] for x,y in b.cells],gear=b.gear) for b in route]))
    atomic(scene.m.run/"route_preparation.json",dict(sim_s=scene.now,phase=scene.phase,
           elapsed_wall_s=time.monotonic()-start,poses=scene.poses,first_travel=[[],["jackal_direct"]],
           blocks=list(map(len,blocks))))
    return path
