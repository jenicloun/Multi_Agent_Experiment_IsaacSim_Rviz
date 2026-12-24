"""Capture every physical collision component for a final-berth reservation."""
import math

import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
from scipy.spatial import ConvexHull


def local_vertices(prim):
    signs=np.array([(x,y,z) for x in (-1,1) for y in (-1,1) for z in (-1,1)])
    if prim.IsA(UsdGeom.Cube):
        return signs*float(UsdGeom.Cube(prim).GetSizeAttr().Get())/2
    if prim.IsA(UsdGeom.Cylinder):
        cylinder=UsdGeom.Cylinder(prim)
        axial="XYZ".index(str(cylinder.GetAxisAttr().Get()))
        radial=[i for i in range(3) if i!=axial]
        angles=np.arange(32)*2*math.pi/32
        radius=float(cylinder.GetRadiusAttr().Get())/math.cos(math.pi/32)
        half=float(cylinder.GetHeightAttr().Get())/2
        points=np.empty((64,3))
        points[:,axial]=np.repeat([-half,half],32)
        points[:,radial[0]]=np.tile(radius*np.cos(angles),2)
        points[:,radial[1]]=np.tile(radius*np.sin(angles),2)
        return points
    if prim.IsA(UsdGeom.Mesh):
        approximation=UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
        if approximation not in ("convexHull","convexDecomposition","none",None):
            raise ValueError(f"unsupported terminal mesh approximation {approximation} at {prim.GetPath()}")
        points=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(),dtype=float)
        return points[ConvexHull(points).vertices]
    raise ValueError(f"unsupported terminal collider {prim.GetTypeName()} at {prim.GetPath()}")


class TerminalGeometry:
    def __init__(self,stage):
        self.stage=stage
        self.catalog={}

    def colliders(self,root):
        if root not in self.catalog:
            cache=UsdGeom.XformCache()
            root_prim=self.stage.GetPrimAtPath(root)
            components=[]
            for prim in Usd.PrimRange(root_prim):
                if not prim.HasAPI(UsdPhysics.CollisionAPI): continue
                if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False: continue
                body=prim
                while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                    body=body.GetParent()
                if not body or not body.GetPath().HasPrefix(root_prim.GetPath()):
                    raise ValueError(f"missing rigid body for terminal collider {prim.GetPath()}")
                transform=np.array(cache.ComputeRelativeTransform(prim,body)[0])
                points=local_vertices(prim)@transform[:3,:3]+transform[3,:3]
                components.append((str(body.GetPath()),points))
            if not components: raise ValueError(f"no active terminal colliders at {root}")
            self.catalog[root]=tuple(components)
        return self.catalog[root]

    def capture(self,roots,base,read_pose):
        # The scene reader returns live PhysX rigid poses. Only collider-to-body
        # geometry is cached. Roll/pitch contribute to both horizontal XY and Z.
        yaw=math.atan2(base[1,0],base[0,0])
        c,s=math.cos(yaw),math.sin(yaw)
        map_axes=np.array([[c,-s],[s,c]])
        poses={}
        shapes=[]
        for root in roots:
            for body,points in self.colliders(root):
                if body not in poses: poses[body]=read_pose(body)
                frame=poses[body]
                world=points@frame[:3,:3].T+frame[:3,3]
                world[:,:2]=(world[:,:2]-base[:2,3])@map_axes
                world.flags.writeable=False
                shapes.append(world)
        return tuple(shapes)
