"""Tool frames for the scenario, including the pregrasp at each long work face."""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from kinematics import Chain,matrix
from assets import CFG,ROOT,kind,starts,yaw_degrees,shuttle_items
DIR_DOWN=Rotation.from_euler("x",math.pi)

def frames_for(name,obj,robot):
    item=kind(name)
    if item=="carton":
        if robot==0:
            x=CFG["carton_size"][0]/2-CFG["carton_wall"]/2
            rot=Rotation.from_euler("y",CFG["cartons"][name].get("panda_tilt_deg",12),degrees=True)*Rotation.from_euler("z",math.pi/2)*DIR_DOWN
            if name=="box1":
                side=CFG["carton_size"][1]/2-CFG["carton_wall"]/2
                approach=Rotation.from_euler("z",-math.pi/2)*rot
                return [obj@matrix((0,-side,CFG["carton_size"][2]+.004),approach)]
            return [obj@matrix((x,CFG["handle_center_y"],CFG["carton_size"][2]+.004),rot)]
        from handles import frames
        spec=CFG["cartons"][name]
        return frames(obj,spec["handle_oblique_deg"],spec.get("handle_roll_deg",(0.,0.)))
    spec=CFG["objects"][item]
    h=spec["size"][2]
    vacuum=robot==2
    if item in ("little_box","driver","camera"):
        # The driver's handle lies at -X. The camera jaws close on the main
        # body, away from the top-mounted lens and controls on its +Y face.
        if item=="driver":
            x,y=-spec["size"][0]/4,0.
        elif item=="camera":
            x,y=-.025,-.0035
        else:
            x,y=0.,0.
        top=h*.83 if item=="camera" else h
        z=top-.001 if vacuum else top*.55
        orientation=DIR_DOWN
        if robot==1 and item in ("driver","camera"):
            # Tilt about the horizontal closing axis. Both OEM finger tips
            # stay at the same height as the jaws open above the tabletop.
            orientation=Rotation.from_euler("z",35,degrees=True)*Rotation.from_euler("y",55,degrees=True)*DIR_DOWN
            if item=="driver":
                x,y,z=-.0519,-.0069,.020
            else:
                x,y,z=-.0312,-.0131,.022
        return [obj@matrix((x,y,z),orientation)]
    x=(spec["size"][0]+spec["bore"])/4
    if vacuum:
        # The suction pad may use any azimuth of a ring's solid radial band.
        toward_base=(obj[:3,:3].T@(np.asarray(CFG["ur_base"])-obj[:3,3]))[:2]
        radial=x*toward_base/np.linalg.norm(toward_base)
        return [matrix(obj[:3,3]+obj[:3,:3]@[*radial,h-.001],DIR_DOWN)]
    if robot==0 and item=="tape_2" and "shuttle" in CFG:
        # Grasp the radial band on the side nearest the chassis. The wrist
        # stays inboard while the fore-facing fingers reach the table.
        dock=CFG["docks"]["husky_table2"]
        side=math.copysign(1.,dock[0]-obj[0,3])
        tilt=CFG["shuttle"].get("rim_grasp_tilt_deg",30)*side
        rotation=Rotation.from_euler("y",tilt,degrees=True)*Rotation.from_euler("z",math.pi/2)*DIR_DOWN
        return [matrix(obj[:3,3]+[side*x,0,h+.014],rotation)]
    # For rings pinch across the radial band, with one finger inside the actual bore.
    if robot==0 and item in ("cable","tape_2"):
        # Both rings are axially symmetric. Pinch the rim toward the open end of the table.
        obj=obj.copy()
        # At table2 use the circular tape rim closest to the Panda. On the
        # measured return pose this avoids the extended wrist's joint-limit branch.
        yaw=CFG["docks"]["husky_table2"][2]+180 if item=="tape_2" else CFG["table_yaw_deg"]
        obj[:3,:3]=Rotation.from_euler("z",yaw,degrees=True).as_matrix()
    r=Rotation.from_euler("z",math.pi/2)*DIR_DOWN
    if robot==0:
        # The lower cable slot is farther off the Panda's centerline than the tape slot.
        tilt=-22 if item=="cable" else -15
        r=Rotation.from_euler("x",tilt,degrees=True)*r
    if robot==1:
        tilt=38 if item=="cable" else 45
        r=Rotation.from_euler("x",-tilt,degrees=True)*r
    z=h*.74
    if robot==0 and item in ("cable","tape_2"):
        # Under gravity the measured Panda pinch was 14 mm below its FK target at table2.
        # Pinch the upper rim and leave space for the downward-tilted fingertip.
        z=h+.006
    return [obj@matrix((x,0,z),r)]


def driver_pad_route(obj, base):
    """UR approach to the wide handle flat when the vertical overhead point is out of reach."""
    length, _, height = CFG["objects"]["driver"]["size"]
    # This point lies on the long top face from -0.44L to -0.095L.
    contact=obj@matrix((-.345*length,0.,height-.001),DIR_DOWN)
    inward=base[:2,3]-contact[:2,3]
    inward/=np.linalg.norm(inward)
    route=[]
    for rise,back in ((.120,.032),(.050,.015),(.020,0.),(0.,0.)):
        frame=contact.copy()
        frame[2,3]+=rise
        frame[:2,3]+=back*inward
        route.append(frame)
    return route


def ready_joints(m):
    from pose_policy import home_joints
    return home_joints(m.models)
