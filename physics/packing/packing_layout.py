"""Bind the surveyed packing layout to one verified release."""
import math
import os
import numpy as np

from assets import CFG
from planner import NAMES

ARM_WORKSPACE_PAD = .14


def handoff_dock(m):
    """Find one short-face berth for the two releases and the two carton handles."""
    from scipy.spatial.transform import Rotation
    from assets import short_face_station, table_point, table_size, starts, yaw_degrees
    from footprint import PEER_PADDING_M
    from grasp_pose import frames_for
    from kinematics import Chain, matrix

    handoff=CFG["handoff"]
    edge=short_face_station(0.)
    heading=math.radians(edge[2]-CFG["piper_work_yaw_deg"])
    normal=np.array([math.cos(heading),math.sin(heading)])
    model=m.models[1]
    z=-model["bounds"][0][2]
    # The parked chassis must clear the sorter's entire handoff workspace
    # with the same drift allowance as the stationary collision check.
    corners=np.vstack([np.asarray(c)[:2]+np.asarray(h)[:2]*np.array([[1,1],[1,-1],[-1,1],[-1,-1]])
                       for c,h in model["self_boxes"]["base_link"]])
    reach=-corners[:,0].min()
    drift=.01+.035*np.linalg.norm(corners,axis=1).max()
    table_z=table_size("table1")[2]+.001
    items=handoff["jackal_batches"][0]
    drops=[matrix([*table_point("table1",handoff["jackal_slots"][n]),table_z],
                  Rotation.from_euler("z",handoff["paired_release_yaw_deg"],degrees=True)) for n in items]
    outer=max((p[:2,3]-edge[:2])@normal for p in drops)
    separation=max(outer+ARM_WORKSPACE_PAD+PEER_PADDING_M+drift,
                   .032+CFG["forward_drive"]["line_tracking_m"])
    minimum=reach+separation
    previous=CFG["docks"]["jackal_direct"]
    maximum=(np.asarray(previous[:2])-edge[:2])@normal
    box=next(k for k,v in CFG["cartons"].items() if v["carrier"]==NAMES[1])
    handles=frames_for(box,matrix(starts()[box],Rotation.from_euler("z",yaw_degrees(box),degrees=True)),1)
    desc=m.model_dir/NAMES[1]/"description.urdf"
    chains=[Chain(desc,side+"_tcp_link") for side in ("left","right")]
    for gap in np.arange(minimum,maximum,m.grid/4):
        station=short_face_station(gap)
        if not m.envelopes.valid(1,*station[:2],heading,.032,None,refine_pixels=True):
            continue
        into_base=np.linalg.inv(matrix([*station[:2],z],Rotation.from_euler("z",heading)))
        try:
            for arm,item,drop,handle in zip(chains,items,drops,handles,strict=True):
                seed=[model["rest"][j] for j in arm.names]
                for target,heights in ((frames_for(item,drop,1)[0],(CFG["carton_size"][2],0.)),(handle,(.085,0.,.105))):
                    joints=seed
                    for height in heights:
                        joints=arm.solve(into_base@matrix((0.,0.,height))@target,joints)
        except ValueError:
            continue
        return station,box,dict(short_edge_map=edge,previous_map=previous,standoff_m=float(gap),
                                hull_front_m=float(reach),arm_clearance_m=float(separation),
                                items=items,box=box,arm_targets_checked=True)
    raise ValueError("table1 짧은 면에서 두 물체와 박스 손잡이 모두에 닿는 도크가 없습니다")


def configure(m):
    if m.version!=CFG["release"]:
        raise ValueError("책상·UR5e 배치의 좌표계와 지도 버전을 재검증하세요")
    m.case.update(factory=False,packing=True,layout_kind="three_tables")
    if CFG.get("cbs_grid")=="occupancy_map":
        m.navigation_grid=m.map.grid
        m.grid=m.navigation_grid.resolution
        m.grid_origin=tuple(m.navigation_grid.centers((0,0)))  # centre of CBS index zero
    else:
        m.grid=CFG["cbs_cell_m"]
        if "cbs_grid_anchor_table" in CFG:
            x,y=CFG["tables"][CFG["cbs_grid_anchor_table"]]
            m.grid_origin=(x%m.grid,(y+CFG.get("cbs_grid_y_phase_m",0.))%m.grid)
        else:
            m.grid_origin=tuple(CFG["cbs_grid_origin"])
    m.packing_policy=os.getenv("PACKING_POLICY","fifo")
    m.cardinal_cbs=m.navigation_grid is not None or "cbs_grid_anchor_table" in CFG
    m.independent_segments=True
    m.advance_disjoint=os.getenv("PACKING_ADVANCE_DISJOINT","0")=="1"
    m.retain_peer=os.environ.get("PACKING_RETAIN_PEER","1")=="1"
    m.max_straight_cells=int(os.environ.get("PACKING_STRAIGHT_CELLS","8"))
    if CFG.get("forward_drive",{}).get("cell_grid"):
        m.max_straight_cells=1
    if not 1<=m.max_straight_cells<=8: raise ValueError("직선 예약 단위는 1~8 셀")
    m.cfg=dict(m.cfg,slot_s=38.,tracking_margin_m=.23,goal_tolerance_m=.014,yaw_tolerance_rad=.035,horizon=math.ceil(160*.084/m.grid) if CFG.get("forward_drive") else 160)
    if "jackal_turn_axle_m" in CFG:
        m.cfg["turn_pivot_m"]=dict(m.cfg["turn_pivot_m"],jackal_piper=CFG["jackal_turn_axle_m"])
    m.radii=[v+m.cfg["tracking_margin_m"] for v in m.body]
    from assets import table_span
    m.case["walls"]=[[*xy,*table_span(name)] for name,xy in CFG["tables"].items()]
    m.case["walls"].append([*CFG["stand"][:2],*CFG["stand_size"][:2]])
    m.walls=m.case["walls"]
    if m.navigation_grid:
        m.occupied_cells=(m.map.occupied[::-1]!=0) | m.navigation_grid.rectangle_mask(m.walls)
        if reference:=CFG.get("corridor_passages"):
            from assets import ASSETS,HERE
            from scipy.ndimage import distance_transform_edt
            import yaml
            source=ASSETS/reference if (ASSETS/reference).is_file() else HERE/reference
            saved=yaml.safe_load(source.read_text())
            if saved["frame"]!="map" or saved["map_image_sha256"]!=m.release["files"][m.release["paths"]["image"]]:
                raise ValueError("기준 통로와 현재 지도의 좌표 기준 불일치")
            import hashlib,json
            prepared=ASSETS/"dock_approaches.json"
            if prepared.is_file():
                record=json.loads(prepared.read_text())
                layout_hash=hashlib.sha256((ASSETS/"layout.yaml").read_bytes()).hexdigest()
                if record["layout_sha256"]==layout_hash and record["map_version"]==m.version and record["reference_run"]==saved["run_id"]:
                    m.prepared_connections=record["robots"]
            m.reference_legs=saved.get("leg_revisions",{})
            m.reference_run=saved["run_id"]
            m.reference_distance={}
            m.reference_edges={}
            m.reference_paths={i:saved.get("ordered_paths",{}).get(name,[]) for i,name in enumerate(NAMES)}
            for i,name in enumerate(NAMES):
                raster=np.ones_like(m.occupied_cells)
                edges=set()
                for a,b in saved["segments_xy_m"][name]:
                    points=np.linspace(a,b,2+math.ceil(math.dist(a,b)/(m.grid/3)))
                    x,y=m.navigation_grid.indices(points).T
                    raster[y,x]=m.occupied_cells[y,x]
                    for left,right in zip(zip(x,y),zip(x[1:],y[1:])):
                        if (sum(abs(a-b) for a,b in zip(left,right))==1
                                and not any(m.occupied_cells[cy,cx] for cx,cy in (left,right))):
                            edges.add(frozenset((left,right)))
                m.reference_distance[i]=distance_transform_edt(raster)
                m.reference_edges[i]=edges
    m.static_edge.cache_clear()
    from footprint import Footprints
    m.envelopes=Footprints(m)
    m.clear_for=m.envelopes.clear
    m.packing_step=m.envelopes.step

    m.docks=[{} for _ in NAMES]
    blocked=[{} for _ in NAMES]
    docks=CFG["docks"].copy()
    paired=CFG["handoff"].get("paired_at_table1")
    if paired:
        berth,box,proof=handoff_dock(m)
        docks["jackal_direct"]=docks["pickup_"+box]=berth
        # The last handoff and pickup share the same parked chassis.
        docks["husky_pickup_box1"]=docks["husky_table1"]
    for i,stations in enumerate(m.docks):
        for key,pose in docks.items():
            xy=m.xy(m.snap(*pose))
            yaw=pose[2] if i==0 else (pose[2]-CFG.get("piper_work_yaw_deg",0))%360
            q=[*xy,math.degrees(m.angle(m.snap(*xy,yaw)[2]))%360] if m.navigation_grid else [*xy,yaw]
            if not m.envelopes.valid(i,*xy,math.radians(q[2]),.025,None,refine_pixels=True):
                if key.startswith("husky")!=(i==0): continue
                if not m.navigation_grid:
                    raise ValueError(f"정밀 도킹 위치에 장애물 {key} {q}")
                # One blocked destination must not prevent other clients from starting.
                # Keep its actual goal cell; the sweep test must still admit the final edge.
                blocked[i][key]=dict(metric_pose=[*pose[:2],yaw],grid_pose=q)

            stations[key]=q
    m.jobs={}
    m.dock_requested_at=[0.,0.]
    for i,name in enumerate(NAMES):
        station=CFG["start_docks"][name]
        trial=os.getenv("PACKING_TRIAL")
        if i==1 and trial in ("handle_box1","handle_box2"):
            station="pickup_"+trial.removeprefix("handle_")
        if trial=="dispatch": station="husky_park" if i==0 else "jackal_fast_wait"
        if trial and trial.startswith("load-"):
            _,carrier,box=trial.split("-")
            if carrier=="husky": station="husky_pickup_"+box if i==0 else "jackal_finished"
            else: station="pickup_"+box if i==1 else "husky_finished"
        dock=m.docks[i][station]
        # The simulation spawns at the authored metric berth. Snapping selects
        # a CBS vertex only; it cannot reposition the chassis or its work surface.
        spawn=([*CFG.get("start_xy_map_m",{}).get(station,docks[station][:2]),(docks[station][2]-(CFG.get("piper_work_yaw_deg",0) if i else 0))%360]
               if m.navigation_grid else dock)
        if m.navigation_grid and not m.envelopes.valid(i,*spawn[:2],math.radians(spawn[2]),.025,None,refine_pixels=True):
            raise ValueError(f"시작 자세에 장애물 {name} {spawn}")
        m.case[name]=dict(start=spawn,goal=dock)
        metric={key:[*pose[:2],(pose[2]-(CFG.get("piper_work_yaw_deg",0) if i else 0))%360]
                for key,pose in docks.items() if key in m.docks[i]}
        m.jobs[name]=dict(docks=m.docks[i],work_poses_map=metric,start_dock=station,start_grid=m.snap(*spawn),start_pose=spawn,blocked_grid_docks=blocked[i])
        if paired and i==1:
            m.jobs[name]["paired_handoff"]=proof
