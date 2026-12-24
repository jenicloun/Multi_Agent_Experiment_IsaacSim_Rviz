"""PhysX 동적 박스와 도킹 받침. 조립체 좌표에서 물리 관절의 두 anchor를 계산한다."""
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def transform(xyz, rot):
    out=np.eye(4)
    out[:3,3]=xyz
    out[:3,:3]=rot.as_matrix()
    return out


def quat(matrix):
    x,y,z,w=Rotation.from_matrix(matrix[:3,:3]).as_quat()
    return Gf.Quatf(float(w),float(x),float(y),float(z))


def urdf_pose(robot, link, positions, stop=None):
    parent={j.find("child").get("link"):j for j in robot.findall("joint")}
    pose=np.eye(4)
    while link in parent and link!=stop:
        j=parent[link]
        o=j.find("origin")
        xyz=np.fromstring(o.get("xyz","0 0 0"),sep=" ") if o is not None else np.zeros(3)
        rpy=np.fromstring(o.get("rpy","0 0 0"),sep=" ") if o is not None else np.zeros(3)
        joint=transform(xyz,Rotation.from_euler("xyz",rpy))
        if j.get("type")=="revolute":
            axis=np.fromstring(j.find("axis").get("xyz"),sep=" ")
            joint=joint@transform([0,0,0],Rotation.from_rotvec(axis*positions[j.get("name")]))
        pose=joint@pose
        link=j.find("parent").get("link")
    return pose
