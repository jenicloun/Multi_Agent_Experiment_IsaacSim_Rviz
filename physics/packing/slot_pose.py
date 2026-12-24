"""Metric landing pose inside the configured slot's accepted position tolerance."""
import math
import numpy as np
from assets import CFG,slot_height

def slot_target(box,name):
    carton=CFG["cartons"][box]
    centre=np.asarray(carton["slots"][name],dtype=float)
    landing=carton.get("slot_landings",{}).get(name,{})
    offset=np.asarray(landing.get("offset_xy",[0.,0.]))
    if np.linalg.norm(offset)>.022:
        raise ValueError(name+" 지정 슬롯의 허용 위치 오차 초과")
    yaw=math.radians(landing.get("yaw_deg",0.))
    c,s=math.cos(yaw),math.sin(yaw)
    pose=np.eye(4)
    pose[:2,:2]=[[c,-s],[s,c]]
    pose[:3,3]=[*centre+offset,slot_height(box,name)]
    return pose
