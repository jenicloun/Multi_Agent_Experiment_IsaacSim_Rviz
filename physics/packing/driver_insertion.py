"""Check the UR's loaded descent into an occupied carton against the actual grasp."""
import math

import numpy as np

from assets import CFG,ROOT,model
from kinematics import Chain
from peer_geometry import _separate


def transformed(frame,points):
    return points@frame[:3,:3].T+frame[:3,3]


class DriverInsertion:
    def __init__(self,scene,arm,carton,table):
        self.carton=carton
        self.started=scene.now
        self.existing=[n for n in CFG["cartons"][carton]["slots"] if scene.location[n]==carton]
        box=scene.pose("/Packing/"+carton)
        self.anchors={n:np.linalg.inv(box)@scene.pose("/Packing/"+n) for n in self.existing}
        self.fixed=[]
        for name,frame,parts in [("table1",table,model("table")),(carton,box,model("carton")),
                                 *((n,box@self.anchors[n],model(n)) for n in self.existing)]:
            for index,(points,_) in enumerate(parts):
                v=transformed(frame,points)
                self.fixed.append((name,index,(v,0.,v.min(axis=0),v.max(axis=0))))
        self.lows=np.array([p[2][2] for p in self.fixed])
        self.highs=np.array([p[2][3] for p in self.fixed])
        self.parts=[]
        self.arm=arm
        self.table=table
        self.base=arm.base_pose()
        from robotiq import robot_description
        desc=scene.m.run/"ur5e_visual.urdf"
        if not desc.exists():
            desc.write_text(robot_description((ROOT/"models/ur5e/ur5e.urdf").read_text()))
        self.chains={}
        q=arm.rig.read()
        for body,vertices in scene.final_geometry.colliders("/World/ur5e"):
            link=body.rsplit("/",1)[-1]
            if link not in self.chains:
                self.chains[link]=Chain(desc,link)
            chain=self.chains[link]
            frame=self.base@chain.fk([q[n] for n in chain.names])
            # PhysX rigid-body axes can differ from the OEM link frame.
            self.add(link,chain,transformed(np.linalg.inv(frame)@scene.pose(body),vertices))
        self.chains["driver"]=arm.chain
        object_in_tcp=np.linalg.inv(scene.offset["driver"][0])
        for vertices,_ in model("driver"):
            self.add("driver",arm.chain,transformed(object_in_tcp,vertices))

    def add(self,link,chain,vertices):
        reach=(sum(np.linalg.norm(transform[:3,3]) for transform,_ in chain.steps)
               +np.linalg.norm(chain.end[:3,3])+np.max(np.linalg.norm(vertices,axis=1)))
        self.parts.append((link,vertices,reach))

    def stable(self,scene):
        inverse=np.linalg.inv(scene.pose("/Packing/"+self.carton))
        for name,anchor in self.anchors.items():
            current=inverse@scene.pose("/Packing/"+name)
            vertices=np.vstack([v for v,_ in model(name)])
            displacement=np.linalg.norm(transformed(current,vertices)-transformed(anchor,vertices),axis=1).max()
            if displacement>.002 or any(n==name and "/Packing/driver/" in path and stamp>=self.started
                                         for (n,path),stamp in scene.recent.items()):
                raise ValueError(f"기존 포장 물체 {name} 움직임/driver 접촉 {displacement:.4f}m")

    def check_motion(self,scene,goal):
        held=bool(scene.attachments.get("driver"))
        initial=self.arm.rig.read()
        differences={n:goal[n]-initial[n] for n in goal}
        max_angle=sum(abs(delta) for delta in differences.values())
        precision=CFG["carton_wall"]/4
        max_reach=max(r for _,_,r in self.parts)
        count=max(1,math.ceil(max_angle*math.sqrt(max_reach/(8*precision))))
        def frames(fraction):
            values={n:initial[n]+fraction*differences.get(n,0.) for n in initial}
            return {name:self.base@chain.fk([values[n] for n in chain.names]) for name,chain in self.chains.items()}
        previous=frames(0.)
        for index in range(1,count+1):
            current=frames(index/count)
            for link,points,radius in self.parts:
                if link=="driver" and not held: continue
                # With simultaneous revolute interpolation, every link vertex has
                # second derivative bounded by reach * (sum of joint turns)^2.
                # The endpoint chord plus this sagitta encloses the continuous sweep.
                bound=radius*(max_angle/count)**2/8
                cloud=np.vstack((transformed(previous[link],points),transformed(current[link],points)))
                lower=cloud.min(axis=0)-bound
                upper=cloud.max(axis=0)+bound
                nearby=np.flatnonzero(np.all((self.highs>=lower)&(self.lows<=upper),axis=1))
                for j in nearby:
                    name,part,fixed=self.fixed[j]
                    if link=="driver" and name==self.carton and part==0: continue  # intended bottom support
                    dz=np.array([0.,0.,bound])
                    moving=(np.vstack((cloud-dz,cloud+dz)),bound,lower,upper)
                    if not _separate(moving,fixed):
                        import json
                        details=dict(t=scene.now,link=link,object=name,part=int(part),count=count,step=index,
                            q=initial,goal=goal,lower=lower.tolist(),upper=upper.tolist(),
                            ref_local=(np.linalg.inv(scene.pose("/Packing/"+self.carton))@scene.pose("/Packing/driver")).tolist())
                        with (scene.m.run/"insertion_conflicts.jsonl").open("a") as out: print(json.dumps(details),file=out)
                        raise ValueError(f"드라이버 슬롯 동작의 충돌 여유 미확인 {link} / {name}:{part}")
            previous=current
