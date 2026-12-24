"""Opposed handle frames. Tool +Y closes across the top strip, +Z enters the hole."""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from kinematics import matrix
from assets import CFG

def frames(box,oblique=0,roll=(0.,0.)):
    angles=oblique if isinstance(oblique,(list,tuple)) else (oblique,oblique)
    width,_,height=CFG["carton_size"]
    if CFG.get("lifting_tab"):
        result=[]
        for sign,degrees in zip((1,-1),angles):
            theta=math.radians(degrees)
            z=np.array([0.,-math.sin(theta),-math.cos(theta)])
            y=np.array([1.,0.,0.])
            rot=Rotation.from_euler("y",sign*12,degrees=True)*Rotation.from_matrix(np.column_stack([np.cross(y,z),y,z]))
            x=sign*(width/2-.006)
            result.append(box@matrix((x,CFG["handle_center_y"],height-.007),rot))
        return result
    rim=(.060+CFG["handle_size"][1]+height)/2
    result=[]
    for sign,degrees,twist in zip((1,-1),angles,roll):
        angle=math.radians(degrees)
        z=np.array([-sign*math.cos(angle),-math.sin(angle),0.])
        y=np.array([0.,0.,1.])
        rot=Rotation.from_matrix(np.column_stack([np.cross(y,z),y,z]))*Rotation.from_euler("z",twist,degrees=True)
        result.append(box@matrix((sign*(width/2-.002),CFG.get("handle_center_y",0.),rim),rot))
    return result
