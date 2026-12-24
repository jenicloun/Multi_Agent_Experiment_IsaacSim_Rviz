"""Bounded IK using the installed OEM chains, including fixed TCP offsets."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from xml.etree import ElementTree as ET

def matrix(xyz=(0,0,0),rot=None):
    m=np.eye(4)
    m[:3,3]=xyz
    if rot is not None: m[:3,:3]=rot.as_matrix()
    return m

class Chain:
    def __init__(self,file,tcp):
        robot=ET.parse(file)
        parent={j.find("child").get("link"):j for j in robot.findall("joint")}
        path=[]
        while tcp in parent:
            joint=parent[tcp]
            path.append(joint)
            tcp=joint.find("parent").get("link")
        self.steps=[]
        self.names=[]
        self.lower=[]
        self.upper=[]
        const=np.eye(4)
        for j in reversed(path):
            o=j.find("origin")
            if o is not None:
                const=const@matrix(np.fromstring(o.get("xyz","0 0 0"),sep=" "),Rotation.from_euler("xyz",np.fromstring(o.get("rpy","0 0 0"),sep=" ")))
            if j.get("type")=="revolute":
                self.steps.append((const,np.fromstring(j.find("axis").get("xyz"),sep=" ")))
                self.names.append(j.get("name"))
                limit=j.find("limit")
                self.lower.append(float(limit.get("lower")))
                self.upper.append(float(limit.get("upper")))
                const=np.eye(4)
        self.end=const
    def fk(self,q):
        m=np.eye(4)
        for (origin,axis),val in zip(self.steps,q):
            m=m@origin@matrix(rot=Rotation.from_rotvec(axis*val))
        return m@self.end
    def solve(self,target,seed,accept=None):
        def err(q):
            at=self.fk(q)
            r=Rotation.from_matrix(target[:3,:3].T@at[:3,:3]).as_rotvec()
            return np.r_[4*(at[:3,3]-target[:3,3]),r]
        low,high=np.array(self.lower),np.array(self.upper)
        rng=np.random.default_rng(502)
        best=float("inf")
        for initial in [seed,*[np.array(seed)+rng.normal(0,1.1,len(seed)) for _ in range(16 if accept else 5)]]:
            # Resolve redundant joints near the seed of each checked branch.
            # This keeps successive Cartesian targets on a continuous elbow posture.
            objective=(lambda q: np.r_[err(q),.018*(q-initial)]) if accept is not None else err
            sol=least_squares(objective,np.clip(initial,low+1e-5,high-1e-5),bounds=(low,high),max_nfev=95)
            d=err(sol.x)
            best=min(best,np.linalg.norm(d[:3])/4)
            if np.linalg.norm(d[:3])<.022 and np.linalg.norm(d[3:])<.065:
                if accept is None or accept(sol.x): return sol.x
        raise ValueError(f"{self.names[0]} IK 목표 {target[:3,3].round(3)} 최소 위치 잔차 {best:.3f} m")
