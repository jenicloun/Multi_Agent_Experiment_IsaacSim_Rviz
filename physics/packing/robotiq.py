"""2F-85. Common metric geometry, measured revolute joints and wrist mount for Isaac and RViz."""
import json,math
from pathlib import Path
import numpy as np
from xml.etree import ElementTree as ET
from scipy.spatial.transform import Rotation
from kinematics import matrix
CACHE=Path(__file__).resolve().parents[1]/"models/robotiq_gripper"
MOTOR="rq_right_outer_joint"
FINGERS=["rq_left_tip","rq_right_tip"]
TOOL=.150
OPEN=.085
ORIGIN=.043548
LIMIT=math.radians(47)
def gap(q):
    return 2*(ORIGIN+.03716*(math.cos(q)-1)-.04343*math.sin(q))
def tip(q):
    return .14842+.03716*math.sin(q)+.04343*(math.cos(q)-1)
def angle(width):
    if not .0001<=width<=OPEN+.000001: raise ValueError(width)
    a,b=0.,LIMIT
    for _ in range(36):
        mid=(a+b)/2
        if gap(mid)>width: a=mid
        else: b=mid
    return (a+b)*.5

def links():
    joints=json.loads((CACHE/"metadata.json").read_text())["joints"]
    zero=np.zeros(3)
    yield "base","tool0",None,0,zero,zero,["base_link"],0
    for side,sign in (("right",1),("left",-1)):
        outer=np.array(joints["finger_joint" if side=="left" else "right_outer_knuckle_joint"])
        pivot=np.array(joints[side+"_inner_finger_joint"])
        back=np.array(joints[side+"_inner_finger_knuckle_joint"])-(pivot-outer)
        prefix="rq_"+side+"_"
        yield prefix+"outer","base",prefix+"outer_joint",sign,outer,zero,[side+"_outer_knuckle",side+"_outer_finger"],.065
        yield prefix+"tip",prefix+"outer",prefix+"tip_joint",-sign,pivot,outer,[side+"_inner_finger",side+"_pad"],.0393
        yield prefix+"rocker","base",prefix+"rocker_joint",sign,back,zero,[side+"_inner_knuckle"],.0273

def color(part):
    if part.endswith("_pad"): return (.035,.045,.052)
    if "knuckle" in part: return (.45,.50,.55)
    if part=="base_link": return (.06,.085,.11)
    return (.14,.19,.24)
def robot_description(xml):
    robot=ET.fromstring(xml)
    if robot.find("./link[@name='rq_base']") is not None: raise ValueError("이미 장착된 2F-85")
    def vec(x): return " ".join(map(str,x))
    for name,parent,joint,sign,point,origin,parts,mass in links():
        name="rq_base" if name=="base" else name
        child=ET.SubElement(robot,"link",name=name)
        for part in parts:
            visual=ET.SubElement(child,"visual",name="rq_"+part)
            ET.SubElement(visual,"origin",xyz=vec(-point))
            ET.SubElement(ET.SubElement(visual,"geometry"),"mesh",filename=(CACHE/(part+".stl")).as_uri(),scale="1 1 1")
            ET.SubElement(ET.SubElement(visual,"material",name="color_rq_"+part),"color",rgba=vec([*color(part),1.]))
        j=ET.SubElement(robot,"joint",name=joint or "tool0_to_rq",type="revolute" if joint else "fixed")
        ET.SubElement(j,"parent",link="rq_base" if parent=="base" else parent)
        ET.SubElement(j,"child",link=name)
        ET.SubElement(j,"origin",xyz=vec(point-origin))
        if joint:
            ET.SubElement(j,"axis",xyz="1 0 0")
            ET.SubElement(j,"limit",lower=str(-LIMIT if sign<0 else 0.),upper=str(LIMIT if sign>0 else 0.),velocity="3",effort="3")
    return ET.tostring(robot,encoding="unicode")
def install(stage,wrist,tool):
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Gf,Vt
    from box_world import quat
    root="/World/ur5e"
    paths={"base":root+"/rq_base"}
    base=next(p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    articulation=PhysxSchema.PhysxArticulationAPI.Apply(base)
    # Resolve the five new closed-link constraints within the existing physics tick.
    articulation.CreateSolverPositionIterationCountAttr(32)
    articulation.CreateSolverVelocityIterationCountAttr(8)
    # Geometry is expressed in the common open-finger base frame by the installed asset.
    # Every physical child body's origin is its pivot. The wrist axis comes from OEM tool0.
    xforms=UsdGeom.XformCache()
    parent_to_root=np.asarray(xforms.ComputeRelativeTransform(stage.GetPrimAtPath(wrist),stage.GetPrimAtPath(root))[0]).T
    initial=parent_to_root@tool
    # The motor housing has its own inertia. Do not use the wrist's unloaded inertia for it.
    base_xf=UsdGeom.Xform.Define(stage,paths["base"])
    base_xf.AddTranslateOp().Set(Gf.Vec3d(*initial[:3,3]))
    base_xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(quat(initial))
    UsdPhysics.RigidBodyAPI.Apply(base_xf.GetPrim())
    UsdPhysics.MassAPI.Apply(base_xf.GetPrim()).CreateMassAttr(.64)
    PhysxSchema.PhysxContactReportAPI.Apply(base_xf.GetPrim()).CreateThresholdAttr(0.)
    mount=UsdPhysics.FixedJoint.Define(stage,root+"/RobotiqJoints/tool0_to_rq")
    mount.CreateBody0Rel().SetTargets([wrist])
    mount.CreateBody1Rel().SetTargets([paths["base"]])
    mount.CreateLocalPos0Attr(Gf.Vec3f(*tool[:3,3]))
    mount.CreateLocalRot0Attr(quat(tool))
    mount.CreateLocalPos1Attr(Gf.Vec3f(0))
    mount.CreateLocalRot1Attr(Gf.Quatf(1))
    raw=np.load(CACHE/"gripper_surface.npz")
    for name,parent,joint,sign,pivot,origin,parts,mass in links():
        if joint:
            path=root+"/"+name
            paths[name]=path
            xf=UsdGeom.Xform.Define(stage,path)
            start=initial@matrix(pivot)
            xf.AddTranslateOp().Set(Gf.Vec3d(*start[:3,3]))
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(quat(start))
            body=xf.GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(body)
            UsdPhysics.MassAPI.Apply(body).CreateMassAttr(mass)
            PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr(0.)
            j=UsdPhysics.RevoluteJoint.Define(stage,root+"/RobotiqJoints/"+joint)
            j.CreateAxisAttr("X")
            j.CreateBody0Rel().SetTargets([paths[parent]])
            j.CreateBody1Rel().SetTargets([path])
            local=matrix(pivot-origin)
            j.CreateLocalPos0Attr(Gf.Vec3f(*local[:3,3]))
            j.CreateLocalRot0Attr(quat(local))
            j.CreateLocalPos1Attr(Gf.Vec3f(0))
            j.CreateLocalRot1Attr(Gf.Quatf(1))
            # As in the asset, the motor alone sets the travel limits. The
            # dependent joints must not fight it at full opening.
            j.CreateLowerLimitAttr(0. if joint==MOTOR else -180.)
            j.CreateUpperLimitAttr(47. if joint==MOTOR else 180.)
            PhysxSchema.JointStateAPI.Apply(j.GetPrim(),"angular").CreatePositionAttr(0.)
            if joint==MOTOR:
                drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
                drive.CreateMaxForceAttr(2.1)
                drive.CreateStiffnessAttr(1.5)
                drive.CreateDampingAttr(.035)
                drive.CreateTargetPositionAttr(0.)
            else:
                coupled=PhysxSchema.PhysxMimicJointAPI.Apply(j.GetPrim(),"rotX")
                coupled.GetReferenceJointRel().AddTarget(root+"/RobotiqJoints/"+MOTOR)
                coupled.GetGearingAttr().Set(float(-sign))
                coupled.GetOffsetAttr().Set(0.)
        else:
            path=paths["base"]
        for part in parts:
            m=UsdGeom.Mesh.Define(stage,path+"/rq_mesh_"+part)
            faces=raw[part+"_faces"]
            v=raw[part+"_vertices"].astype(float)
            v=v-pivot
            m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
            m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces),3,np.int32)))
            m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel().astype(np.int32)))
            m.CreateSubdivisionSchemeAttr("none")
            m.CreateDisplayColorAttr([color(part)])
            m.CreateDoubleSidedAttr(True)
            prim=m.GetPrim()
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
            shape=PhysxSchema.PhysxCollisionAPI.Apply(prim)
            shape.CreateContactOffsetAttr(.00055)
            shape.CreateRestOffsetAttr(0.)
    raw.close()
