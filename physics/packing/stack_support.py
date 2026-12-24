"""Verify support on measured workpieces for both the camera and tape stack."""
from functools import lru_cache
import math

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from assets import CFG, kind, model

# The object USD uses this PhysX contact offset on every convex piece.
CONTACT_OFFSET = .0015
SLOT_TOLERANCE = .022
ANGLE_TOLERANCE = .18
# Maximum measured angular change during the touchdown stability interval.
SETTLED_ANGLE = .02


@lru_cache(maxsize=3)
def solids(name):
    return tuple((v, ConvexHull(v)) for v, _ in model(kind(name)))


@lru_cache(maxsize=1)
def camera_geometry():
    points = np.vstack([v for v, _ in solids("camera")])
    sole = points[np.abs(points[:, 2]) < 1e-9, :2]
    sole = sole[ConvexHull(sole).vertices]
    volume, moment = 0., np.zeros(3)
    for vertices, hull in solids("camera"):
        inside = vertices.mean(axis=0)
        for face in hull.simplices:
            triangle = vertices[face]
            weight = abs(np.linalg.det(triangle-inside)) / 6.
            moment += weight * (triangle.sum(axis=0)+inside) / 4.
            volume += weight
    return points, sole, moment/volume


def transformed(points, tf):
    return points @ tf[:3, :3].T + tf[:3, 3]


def clipped(triangle, planes):
    # Clip the driver's upper triangle to the vertical projection of the camera sole.
    points = triangle
    for normal_x, normal_y, offset in planes:
        if not len(points): break
        values = points[:, 0]*normal_x + points[:, 1]*normal_y + offset
        if values.max() <= 1e-10: continue
        if values.min() > 1e-10: return []
        result = []
        for a, b, va, vb in zip(points, np.roll(points, -1, axis=0), values, np.roll(values, -1)):
            if va <= 1e-10: result.append(a)
            if (va <= 1e-10) != (vb <= 1e-10):
                result.append(a+(va/(va-vb))*(b-a))
        points = np.asarray(result)
    return points


def bearing(camera, driver, angular_uncertainty=ANGLE_TOLERANCE, *, measured_margin=False):
    """Gravity support plane beneath the measured CoM, clipped to the finite sole."""
    _, sole, com = camera_geometry()
    sole_xyz = transformed(np.column_stack((sole, np.zeros(len(sole)))), camera)
    com_world = transformed(com, camera)
    sole_planes = ConvexHull(sole_xyz[:, :2]).equations
    sole_min,sole_max=sole_xyz.min(axis=0)[:2],sole_xyz.max(axis=0)[:2]
    patches = []
    for vertices, hull in solids("driver"):
        world = transformed(vertices, driver)
        if np.any(world.max(axis=0)[:2]<sole_min) or np.any(world.min(axis=0)[:2]>sole_max):
            continue
        upward = hull.equations[:, :3] @ driver[2, :3] > 1e-6
        for face in hull.simplices[upward]:
            part = clipped(world[face], sole_planes)
            if len(part) >= 3: patches.extend(part)
    if len(patches) < 4: return None
    cloud = np.unique(np.round(patches, 10), axis=0)
    if len(cloud) < 4 or np.linalg.matrix_rank(cloud-cloud[0]) < 3: return None
    seen = set()
    best=None
    for plane in ConvexHull(cloud).equations:
        normal = plane[:3]
        if normal[2] < math.cos(ANGLE_TOLERANCE): continue
        key = tuple(np.round(plane, 7))
        if key in seen: continue
        seen.add(key)
        contact = cloud[np.abs(cloud @ normal+plane[3]) < 1e-8, :2]
        if len(contact) < 3 or np.linalg.matrix_rank(contact-contact[0]) < 2: continue
        bounds = ConvexHull(contact).equations
        margin = float(-np.max(bounds[:, :2] @ com_world[:2] + bounds[:, 2]))
        # The observed pose already includes the current tilt. Use the full
        # planning uncertainty for a target, and measured stability at rest.
        required = CONTACT_OFFSET + com[2]*math.sin(angular_uncertainty)
        if margin < required and not measured_margin: continue
        z = -(normal[:2] @ camera[:2, 3]+plane[3])/normal[2]
        proof=(margin, float(z), float(math.acos(min(1., normal[2]))))
        if not measured_margin: return proof
        if best is None or margin>best[0]: best=proof
    return best


def clearance(scene, camera, box, support, item="camera"):
    carton = np.linalg.inv(scene.pose("/Packing/"+box))
    points = transformed(np.vstack([v for v,_ in solids(item)]), carton@camera)
    low, high = points.min(axis=0), points.max(axis=0)
    inner = np.asarray(CFG["carton_size"][:2])/2-CFG["carton_wall"]
    room = float(min(np.min(inner-high[:2]),np.min(low[:2]+inner),CFG["carton_size"][2]-high[2]))
    # Use the same enclosing boxes as the final inventory check, including the
    # actual position of the existing small box and all interior handle pieces.
    others = [v for v, _ in model("carton")]
    for name in CFG["cartons"][box]["slots"]:
        if name in (item,support) or scene.location.get(name) != box: continue
        tf = carton @ scene.pose("/Packing/"+name)
        others.append(transformed(np.vstack([v for v, _ in solids(name)]),tf))
    for vertices in others:
        gap = max(np.max(vertices.min(axis=0)-high),np.max(low-vertices.max(axis=0)))
        room = min(room, float(gap))
    return room


def ring_bearing(top, bottom, name, support):
    """Lower bound on the shared radial band of the two measured polygonal rings."""
    upper,lower=(CFG["objects"][kind(n)] for n in (name,support))
    tilt=math.acos(float(np.clip(top[:3,2]@bottom[:3,2],-1.,1.)))
    centre=bottom[:3,3]+bottom[:3,2]*lower["size"][2]
    shift=float(np.linalg.norm(top[:2,3]-centre[:2]))
    # The inner radius uses the farthest vertex. At the outer edge the
    # minimum apothem of the actual collision facets is the safe radius.
    apothem=min(float(np.linalg.norm((face[1,:2]+face[2,:2])/2))
                 for n in (name,support) for face,_ in solids(n))
    band=apothem*math.cos(tilt)-max(upper["bore"],lower["bore"])/2-shift
    if tilt>.09 or bottom[2,2]<math.cos(.09) or band<=2*CONTACT_OFFSET: return None
    return (float(band),float(centre[2]),float(tilt))


def stack_target(scene, name, support, destination):
    box = next(b for b, spec in CFG["cartons"].items() if spec.get("stacked_on", {}).get(name)==support)
    driver = scene.pose("/Packing/"+support)
    carton = scene.pose("/Packing/"+box)
    slot = transformed(np.array([*CFG["cartons"][box]["slots"][name],0.]),carton)[:2]
    if "bore" in CFG["objects"][kind(name)]:
        # A nominal slot can be several mm from the settled lower tape.
        # Keep the measured grip azimuth, centre its ring on the real rim.
        target=destination.copy()
        target[:3,3]=driver[:3,3]+driver[:3,2]*CFG["objects"][kind(support)]["size"][2]
        if (not ring_bearing(target,driver,name,support)
            or np.linalg.norm(target[:2,3]-slot)>SLOT_TOLERANCE-CONTACT_OFFSET
            or clearance(scene,target,box,support,name)<=CONTACT_OFFSET):
            raise ValueError(name+" 실측 하단 테이프의 지지면·박스 여유 부족")
        return target
    along = driver[:2,0].copy()
    along /= np.linalg.norm(along)
    across = np.array([-along[1],along[0]])
    com = transformed(camera_geometry()[2],destination)
    correction = np.dot(driver[:2,3]-com[:2],across)
    # First centre the CoM on the measured ridge. Search nearby positions only
    # if needed to retain the original slot, surrounding pieces and carton walls.
    base = destination.copy()
    base[:2,3] += across*correction
    steps = np.arange(-SLOT_TOLERANCE, SLOT_TOLERANCE+CONTACT_OFFSET, CONTACT_OFFSET)
    across_steps=[0.,-CONTACT_OFFSET,CONTACT_OFFSET]
    for direction in (-1.,1.):
        across_steps.extend(direction*CONTACT_OFFSET*np.arange(2,math.ceil(CFG["objects"]["driver"]["size"][1]/(2*CONTACT_OFFSET))+1))
    shifts={(float(a),float(b)) for a in (0.,*steps) for b in across_steps}
    shifts=sorted(shifts,key=lambda d:(math.hypot(*d),d))
    # Allow for the landing displacement measured after vertical descent.
    # Prefer a pose with spare support on every side, even if the first
    # nominally valid target is slightly closer to the slot centre.
    required=CONTACT_OFFSET+camera_geometry()[2][2]*math.sin(ANGLE_TOLERANCE)
    best=None
    best_margin=-math.inf
    for x, y in shifts:
        target = base.copy()
        target[:2,3] += x*along+y*across
        slot_room=SLOT_TOLERANCE-np.linalg.norm(target[:2,3]-slot)
        if slot_room<CONTACT_OFFSET: continue
        proof = bearing(target,driver)
        if proof is None: continue
        target[2,3] = proof[1]
        room=clearance(scene,target,box,support)
        pose_room=.023-np.linalg.norm(target[:3,3]-destination[:3,3])
        if room<CONTACT_OFFSET or pose_room<=0.: continue
        margin=min(proof[0]-required,room-CONTACT_OFFSET,slot_room,pose_room)
        if margin>best_margin:
            best,best_margin=target,margin
        if best_margin>=2*CONTACT_OFFSET: break
    if best is not None: return best
    raise ValueError(f"{name} 고정 슬롯에서 실측 {support} 상단과 박스 내부의 안정 지지 위치 없음")


def stack_seated(scene, name, support, destination, measured_tilt=SETTLED_ANGLE):
    camera, driver = (scene.pose("/Packing/"+n) for n in (name,support))
    angle = Rotation.from_matrix(destination[:3,:3].T@camera[:3,:3]).magnitude()
    if angle >= ANGLE_TOLERANCE or np.linalg.norm(camera[:3,3]-destination[:3,3]) >= .023: return False
    box=next(b for b, spec in CFG["cartons"].items() if spec.get("stacked_on",{}).get(name)==support)
    local=np.linalg.inv(scene.pose("/Packing/"+box))@camera
    if np.linalg.norm(local[:2,3]-CFG["cartons"][box]["slots"][name])>SLOT_TOLERANCE: return False
    if measured_tilt>SETTLED_ANGLE: return False
    proof = (ring_bearing(camera,driver,name,support) if "bore" in CFG["objects"][kind(name)]
             else bearing(camera,driver,measured_tilt))
    return bool(proof and abs(camera[2,3]-proof[1])<2*CONTACT_OFFSET
                and clearance(scene,camera,box,support,name)>0.)


def compensate_touch(scene, support, desired, actual, previous):
    """Choose an above-contact aim point using this grip's measured landing bias."""
    driver=scene.pose("/Packing/"+support)
    box=next(b for b,spec in CFG["cartons"].items() if spec.get("stacked_on",{}).get("camera")==support)
    slot=transformed(np.r_[CFG["cartons"][box]["slots"]["camera"],0.],scene.pose("/Packing/"+box))[:2]
    com_height=camera_geometry()[2][2]
    error=desired[:2,3]-actual[:2,3]
    best=previous.copy()
    score=-math.inf
    for fraction in np.linspace(0.,1.,17):
        adjustment=previous+fraction*error
        aim=desired.copy()
        aim[:2,3]+=adjustment
        # Both the commanded and expected touchdown stay on the real support.
        # Allow for a landing offset only during approach. Release uses the
        # unadjusted slot and the measured pose.
        predicted=actual.copy()
        predicted[:2,3]+=fraction*error
        a=bearing(aim,driver)
        b=bearing(predicted,driver,SETTLED_ANGLE)
        if not a or not b: continue
        if min(clearance(scene,aim,box,support),clearance(scene,predicted,box,support))<=CONTACT_OFFSET: continue
        if max(np.linalg.norm(p[:2,3]-slot) for p in (aim,predicted))>=SLOT_TOLERANCE: continue
        spare=min(a[0]-CONTACT_OFFSET-com_height*math.sin(ANGLE_TOLERANCE),
                  b[0]-CONTACT_OFFSET-com_height*math.sin(SETTLED_ANGLE))
        if spare>score:
            best,score=adjustment,spare
    return best
