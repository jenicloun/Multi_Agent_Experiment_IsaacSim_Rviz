"""Photo-dimensioned compound solids. USD and RViz use the same metre-scale vertices."""
from pathlib import Path
import math
import os
import struct
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PIN=ROOT/"workcell"
CFG=yaml.safe_load((PIN/"layout.yaml").read_text())
if shared:=CFG.get("handoff",{}).get("panda_piper_slot"):
    CFG["handoff"]["table1_slots"]=[CFG["handoff"]["jackal_slots"][shared]]
if "stand_size" in CFG:
    stand_xy=np.asarray(CFG["stand"][:2])
    plate_xy=stand_xy-np.asarray(CFG["stand_size"][:2])/2+CFG["ur_plate_center_from_min"]
    CFG["ur_base"]=[*map(float,plate_xy),CFG["stand"][2]+CFG["stand_size"][2]+CFG["ur_plate_size"][2]]
ASSETS=PIN
FACES = [(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),
         (1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
WHITE=(.78,.78,.75)
DARK=(.10,.11,.12)
METAL=(.42,.44,.45)
PAPER=(.61,.40,.23)

def block(center, size, color):
    x,y,z=np.array(size)/2
    base=np.array([[-x,-y],[x,-y],[x,y],[-x,y]])
    verts=[[*point,h] for h in (-z,z) for point in base]
    return np.array(center)+verts,color

def table_size(name):
    if name==CFG.get("split_top_table","table2"):
        return CFG.get("split_top_size",CFG.get("table2_size",CFG["table_size"]))
    return CFG["table_size"]

def shuttle_items(policy):
    items=[name for name,(table,_,_) in CFG["initial"].items() if table=="table2"]
    first=next((support for spec in CFG["cartons"].values() for support in spec.get("stacked_on",{}).values() if support in items), None)
    return sorted(items,key=lambda name:(name!=first,name))

def slot_height(box, item):
    support=CFG["cartons"][box].get("stacked_on", {}).get(item)
    return CFG["carton_wall"] + (CFG["objects"][kind(support)]["size"][2] if support else 0.)

def model(name):
    if name in ("little_box", "driver", "camera"):
        from replacement_objects import object_shapes
        return object_shapes(name, CFG["objects"][name]["size"])
    shapes=[]
    def add(c,s,color):
        shapes.append(block(c,s,color))
    if name==CFG.get("split_top_table","table2") and ("split_top_size" in CFG or "table2_size" in CFG):
        w,d,h=table_size(name)
        thick=CFG.get("split_top_thickness",CFG.get("table2_top_thickness"))
        for sign in (-1,1):
            add((sign*w/4,0,h-thick/2),(w/2-.001,d,thick),WHITE)
        for sign in (-1,1):
            x=sign*(w/2-.09)
            for y in (-d/2+.05,d/2-.05):
                add((x,y,(h-thick)/2),(.022,.022,h-thick),DARK)
            add((x,0,.018),(.022,d-.08,.022),DARK)
    elif name=="table" or name in CFG["tables"]:
        w,d,h=CFG["table_size"]
        add((0,0,h-.013),(w,d,.026),WHITE)
        for x in (-w/2+.06,w/2-.06):
            for y in (-d/2+.055,d/2-.055):
                add((x,y,(h-.026)/2),(.035,.035,h-.026),WHITE)
            add((x,0,h-.045),(.035,d-.09,.04),WHITE)
        for y in (-d/2+.055,d/2-.055):
            add((0,y,h-.045),(w-.1,.035,.04),WHITE)
    elif name=="stand":
        w,d,h=CFG["stand_size"]
        wheel=h-.606
        add((0,0,(h+wheel-.02)/2),(w-.015,d-.015,h-wheel-.02),(.57,.58,.59))
        add((0,0,h-.01),(w,d,.020),METAL)
        pw,pd,thickness=CFG["ur_plate_size"]
        dx,dy=np.asarray(CFG["ur_plate_center_from_min"])-np.array([w,d])/2
        add((dx,dy,h+thickness/2),(pw,pd,thickness),(.70,.71,.72))
        for x in (-w/2+.04,w/2-.04):
            for y in (-d/2+.04,d/2-.04):
                add((x,y,wheel/2),(.052,.044,wheel),DARK)
    elif name=="carton":
        w,d,h=CFG["carton_size"]
        t=CFG["carton_wall"]
        gap,opening=CFG["handle_size"]
        lower=.060
        add((0,0,t/2),(w,d,t),PAPER)
        for y in (-d/2+t/2,d/2-t/2):
            add((0,y,(h+t)/2),(w-2*t,t,h-t),PAPER)
        for x in (-w/2+t/2,w/2-t/2):
            add((x,0,(lower+t)/2),(t,d,lower-t),PAPER)
            add((x,0,(lower+opening+h)/2),(t,d,h-lower-opening),PAPER)
            center=CFG.get("handle_center_y",0.)
            for low,high in ((-d/2,center-gap/2),(center+gap/2,d/2)):
                add((x,(low+high)/2,lower+opening/2),(t,high-low,opening),PAPER)
        if tab:=CFG.get("lifting_tab"):
            opening_depth,opening_width=tab["opening_depth"],tab["opening_width"]
            rail,thickness=tab["rail"],tab["thickness"]
            for sign in (-1,1):
                direction=-1 if tab.get("inset") else 1
                ends=sign*(w/2+direction*(opening_depth+rail/2))
                add((ends,center,tab.get("grip_z",h)-thickness/2),(rail,opening_width+2*rail,thickness),PAPER)
                drop=tab.get("folded_drop",0.)
                if drop:
                    add((ends,center,tab.get("grip_z",h)-thickness-drop/2),(thickness,opening_width+2*rail,drop),PAPER)
                for side in (-1,1):
                    add((sign*(w/2+direction*(opening_depth-t)/2),center+side*(opening_width+rail)/2,tab.get("grip_z",h)-thickness/2),
                        (opening_depth+t,rail,thickness),PAPER)
    else:
        obj=CFG["objects"][name]
        inner,outer,h=obj["bore"]/2,obj["size"][0]/2,obj["size"][2]
        color={"cable":METAL,"tape_1":(.49,.27,.11),"tape_2":(.91,.71,.12)}[name]
        for k in range(24):
            a,b=[2*math.pi*j/24 for j in (k,k+1)]
            poly=[(r*math.cos(t),r*math.sin(t)) for r,t in ((inner,a),(outer,a),(outer,b),(inner,b))]
            shapes.append((np.array([[x,y,z] for z in (0,h) for x,y in poly]),color))
    return shapes

def kind(name):
    if name in ("tape_2_a","tape_2_b"): return "tape_2"
    if name.startswith("cable"): return name.split("_")[0]
    if name.startswith("box"): return "carton"
    if name.startswith("table"): return "table"
    return name

def furniture(name):
    return model(name if name in CFG["tables"] else kind(name))

def table_span(name="table1"):
    # Use the top slab's authored vertices and its actual Z rotation.
    vertices=np.vstack([v for v,_ in furniture(name)])[:,:2]
    a=math.radians(CFG["table_yaw_deg"])
    rotation=np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])
    return np.ptp(vertices@rotation,axis=0).round(8).tolist()

for dock,(dx,dy,yaw) in CFG.get("table3_dock_offsets",{}).items():
    x,y=CFG["tables"]["table3"]
    CFG["docks"][dock]=[x+dx,y+dy,yaw]

# Face the actual work surface at each end. Register its centre and normal
# as the task goal; CBS chooses the intervening cells and turning vertices.
if "shuttle" in CFG:
    shuttle=CFG["shuttle"]
    receiver,source=shuttle["center_table"],shuttle["source_table"]
    theta=math.radians(CFG["table_yaw_deg"])
    for table,other in ((receiver,source),(source,receiver)):
        length,width,_=table_size(table)
        center=np.asarray(CFG["tables"][table])
        long_axis=theta if length>=width else theta+math.pi/2
        normal=np.array([-math.sin(long_axis),math.cos(long_axis)])
        if np.dot(np.asarray(CFG["tables"][other])-center,normal)<0: normal=-normal
        inward=math.degrees(math.atan2(-normal[1],-normal[0]))
        if table==source and "start_face" in shuttle:
            start=shuttle["start_face"]
            on_center=center+normal*(min(length,width)/2+start["standoff_m"])
            CFG["docks"]["husky_table2_start"]=[*map(float,on_center),round(inward+start.get("yaw_from_inward_deg",0),8)%360]
        xy=center+normal*(min(length,width)/2+shuttle["chassis_to_edge_m"][table])
        along=(shuttle["long_face_center_offset_m"].get(table,0.) if "long_face_center_offset_m" in shuttle
               else shuttle.get("long_face_center_offset_cells",{}).get(table,0)*CFG["cbs_cell_m"])
        xy+=along*np.array([math.cos(long_axis),math.sin(long_axis)])
        heading=(inward+shuttle.get("docking_yaw_from_inward_deg",{}).get(table,0))%360
        CFG["docks"]["husky_"+table]=[*map(float,xy),round(heading,8)%360]
    CFG["docks"]["husky_pickup_box1"]=CFG["docks"]["husky_"+receiver].copy()

def yaw_degrees(name):
    if name=="stand": return 0.
    return CFG["table_yaw_deg"]+CFG["cartons"].get(name,{}).get("yaw",0)

def table_point(table,xy):
    ang=math.radians(CFG["table_yaw_deg"])
    c,s=math.cos(ang),math.sin(ang)
    return np.array(CFG["tables"][table])+np.array([[c,-s],[s,c]])@xy

# Approach along the outward normal of the positive short end. Its centre
# and normal follow the top even when table1 is moved on the occupancy map.
def short_face_station(clearance):
    length,width,_=table_size("table1")
    yaw=math.radians(CFG["table_yaw_deg"])
    normal=np.array([math.cos(yaw),math.sin(yaw)])
    if width>length:
        normal=np.array([-normal[1],normal[0]])
    point=np.array(CFG["tables"]["table1"])+(max(length,width)/2+clearance)*normal
    return [*map(float,point),math.degrees(math.atan2(-normal[1],-normal[0]))%360]

for station,clearance in CFG.get("short_face_standoff_m",{}).items():
    CFG["docks"][station]=short_face_station(clearance)

if exact:=CFG.get("exact_archive"):
    import json
    source=ASSETS/exact if PIN.is_dir() else HERE/exact
    EXACT=json.loads(source.read_text())
    for index,bindings in enumerate(EXACT["trip_revisions"]):
        for dock,revisions in bindings.items():
            x,y,h=EXACT["plans"][revisions[-1]-1]["paths"][index][-1]
            CFG["docks"][dock]=[x,y,math.degrees(h)%360]
    for i,station in enumerate(("husky_table2_start","table3")):
        x,y,h=EXACT["plans"][0]["paths"][i][0]
        CFG["docks"][station]=[x,y,math.degrees(h)%360]
else:
    EXACT=None

def starts():
    positions={n:[*xy,0.] for n,xy in CFG["tables"].items()}
    positions["stand"]=CFG["stand"]
    def seated(table,xy):
        return [*table_point(table,xy),table_size(table)[2]+.001]
    for n,(table,x,y) in CFG["initial"].items(): positions[n]=seated(table,(x,y))
    for n,box in CFG["cartons"].items(): positions[n]=seated("table1",box["start"])
    return positions
