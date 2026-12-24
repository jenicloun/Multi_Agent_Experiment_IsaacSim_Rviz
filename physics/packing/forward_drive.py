"""Forward differential-drive primitives between cardinal chassis poses."""
import math
from functools import lru_cache
from typing import NamedTuple

import numpy as np


class DockShift(NamedTuple):
    """A reversible departure from a manipulation berth to a staging cell."""
    turn: float
    along: float
    base_ahead_m: float = 0.


def dock_offsets(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    c,s=math.cos(a[2]),math.sin(a[2])
    return dx*c+dy*s,-dx*s+dy*c


def dock_sample_bound(a,b,reach,intervals,base_ahead_m=0.):
    """Maximum travel of a collision vertex from the nearest reservation sample."""
    along,lateral=dock_offsets(a,b)
    max_speed=math.hypot(along,1.5*lateral)
    max_yaw_rate=6*abs(lateral/along)
    return (max_speed+(reach+abs(base_ahead_m))*max_yaw_rate)/(2*intervals)


def dock_duration(a,b,speed,yaw_rate):
    """Bound time on each sampled interval, allowing speed to vary with curvature."""
    along,lateral=dock_offsets(a,b)
    t=np.linspace(0.,1.,65)
    slope=6*t*(1-t)
    ends=np.maximum(slope[1:],slope[:-1])
    linear=np.hypot(along,lateral*ends)
    ratio=lateral/along
    turn=(6*abs(ratio)*np.maximum(np.abs(1-2*t[1:]),np.abs(1-2*t[:-1]))
          /(1+(ratio*np.minimum(slope[1:],slope[:-1]))**2))
    return float(np.maximum(linear/speed,turn/yaw_rate).mean())


def dock_center_from_base(pose,initial_heading,base_ahead_m):
    """Map the booked base_link pose to the rolling axle's translated start frame."""
    x,y,h=pose
    return (x-base_ahead_m*(math.cos(h)-math.cos(initial_heading)),
            y-base_ahead_m*(math.sin(h)-math.sin(initial_heading)),h)


def dock_pose(a,b,t,base_ahead_m=0.):
    if t==0.: return a
    if t==1.: return b
    along,lateral=dock_offsets(a,b)
    c,s=math.cos(a[2]),math.sin(a[2])
    side=lateral*t*t*(3-2*t)
    heading=a[2]+math.atan(6*lateral*t*(1-t)/along)
    # The skid axle follows the tangent, while the measured base moves
    # laterally by the rotation of its fixed lever arm about that axle.
    return (a[0]+along*t*c-side*s+base_ahead_m*(math.cos(heading)-c),
            a[1]+along*t*s+side*c+base_ahead_m*(math.sin(heading)-s),heading)


def neighbors(state, axle_cells, radii, left_axle_cells=None, allow_reverse=False):
    x,y,h=state
    headings=((1,0),(0,1),(-1,0),(0,-1))
    dx,dy=headings[h]
    yield x+dx,y+dy,h
    if allow_reverse:
        yield x-dx,y-dy,h
    for sign in (-1,1):
        next_heading=(h+sign)%4
        axle=left_axle_cells if sign>0 and left_axle_cells is not None else axle_cells
        nx,ny=headings[next_heading]
        for radius in radii:
            # The skid axle follows a forward quarter circle. At radius zero
            # opposite wheel velocities turn it in place.
            yield (x+(axle+radius)*dx+(radius-axle)*nx,
                   y+(axle+radius)*dy+(radius-axle)*ny,next_heading)
    yield state


@lru_cache(maxsize=48000)
def primitive(a,b,axle,grid,radii,allow_reverse=False):
    turn=math.remainder(b[2]-a[2],2*math.pi)
    dx,dy=b[0]-a[0],b[1]-a[1]
    c,s=math.cos(a[2]),math.sin(a[2])
    along,cross=dx*c+dy*s,-dx*s+dy*c
    if abs(turn)<1e-6:
        if abs(cross)>1e-5 or (along < -1e-5 and not allow_reverse): return None
        return (0.,along if abs(along)>1e-5 else 0.)
    if abs(abs(turn)-math.pi/2)>1e-5: return None
    sign=math.copysign(1.,turn)
    radius=along-axle
    cells=round(radius/grid)
    if cells not in radii or abs(radius-cells*grid)>1e-5 or abs(cross-sign*(radius-axle))>1e-5:
        return None
    return turn,cells*grid


@lru_cache(maxsize=10000)
def samples(a,b,axle,segment):
    if isinstance(segment,DockShift):
        return tuple(dock_pose(a,b,t,segment.base_ahead_m) for t in np.linspace(0.,1.,65))
    turn,radius=segment
    if not turn:
        return ((a[0],a[1],a[2]),(b[0],b[1],b[2]))
    sign=math.copysign(1.,turn)
    c,s=math.cos(a[2]),math.sin(a[2])
    cx,cy=a[0]+axle*c-sign*radius*s,a[1]+axle*s+sign*radius*c
    return tuple((cx+sign*radius*math.sin(h)-axle*math.cos(h),
                  cy-sign*radius*math.cos(h)-axle*math.sin(h),h)
                 for h in np.linspace(a[2],a[2]+turn,65))


def dock_projection(book,pose):
    """Find the centre-line reference and its curvature using the measured point."""
    points=np.asarray(book)
    xy=np.asarray(pose[:2])
    delta=np.diff(points[:,:2],axis=0)
    lengths=np.linalg.norm(delta,axis=1)
    fractions=np.clip(np.einsum("ij,ij->i",xy-points[:-1,:2],delta)/lengths**2,0.,1.)
    projected=points[:-1,:2]+fractions[:,None]*delta
    index=int(np.argmin(np.linalg.norm(projected-xy,axis=1)))
    fraction=fractions[index]
    turn=math.remainder(points[index+1,2]-points[index,2],2*math.pi)
    reference=points[index,2]+fraction*turn
    error=math.remainder(reference-pose[2],2*math.pi)
    offset=projected[index]-xy
    c,s=math.cos(reference),math.sin(reference)
    remaining=lengths[index]*(1.-fraction)+lengths[index+1:].sum()
    return remaining,turn/lengths[index],-offset[0]*s+offset[1]*c,error,offset,reference


def dock_feedback(book,pose,body_vertices):
    """Projection, heading error and whole-body tracking error on a reserved connector."""
    remaining,curvature,side,error,offset,reference=dock_projection(book,pose)
    points=np.asarray(book)
    xy=np.asarray(pose[:2])
    c,s=math.cos(reference),math.sin(reference)
    dc,ds=c-math.cos(pose[2]),s-math.sin(pose[2])
    hull=np.asarray(body_vertices)
    displacement=offset+hull@np.array([[dc,ds],[-ds,dc]])
    # When a skid base lags sideways relative to its heading, the reference
    # with the nearest centre need not be the nearest *reserved footprint*.
    # Every tested pose below already belongs to this single docking lease.
    dc=np.cos(points[:,2])-math.cos(pose[2])
    ds=np.sin(points[:,2])-math.sin(pose[2])
    delta=points[:,:2]-xy
    ex=delta[:,0,None]+dc[:,None]*hull[:,0]-ds[:,None]*hull[:,1]
    ey=delta[:,1,None]+ds[:,None]*hull[:,0]+dc[:,None]*hull[:,1]
    nearest_hull=np.maximum(np.abs(ex).max(axis=1),np.abs(ey).max(axis=1)).min()
    deviation=min(float(nearest_hull),float(np.max(np.abs(displacement))))
    return remaining,curvature,side,error,deviation


@lru_cache(maxsize=256)
def dock_steering_path(book,base_ahead):
    return tuple(dock_center_from_base(point,book[0][2],base_ahead) for point in book)


def follow_dock(book,pose,direction,limits,tol,yaw_tol,tracking,body_vertices,twist,
                pivot_entry=None,handover=None,dock_error=None,base_ahead=0.,line_error=None,handover_braked=None,
                terminal_alignment=None):
    remaining,curvature,side,error,deviation=dock_feedback(book,pose,body_vertices)
    if deviation>tracking and (dock_error is None or dock_error(book,deviation)>tracking):
        return (0.,0.),False,"FORWARD_EDGE_REPLAN"
    vlim,wlim=limits
    terminal_yaw=math.remainder(book[-1][2]-pose[2],2*math.pi)
    arrival=math.dist(book[-1][:2],pose[:2])<tol if pivot_entry is None else pivot_entry
    if handover:
        next_pose,next_budget=handover
        terminal=book[-1]
        dx,dy=terminal[0]-pose[0],terminal[1]-pose[1]
        c,s=math.cos(terminal[2]),math.sin(terminal[2])
        half_cell=math.dist(terminal[:2],next_pose[:2])/2
        inside=(abs(dx*c+dy*s)<(half_cell if base_ahead else tol) and abs(-dx*s+dy*c)<half_cell)
        if inside:
            fits=(straight_feedback(terminal,next_pose,pose,body_vertices)[0]<=next_budget or
                  (line_error is not None and line_error(terminal,next_pose)<=next_budget))
            if base_ahead and fits and handover_braked is not None and not handover_braked():
                # Both leases contain the measured base. Keep this lease while
                # its residual rotation and forward momentum are braked.
                omega=2.6*(terminal_yaw-twist[2]*(1/15+.225*abs(twist[2])/wlim))
                return (0.,float(np.clip(omega,-wlim,wlim))),False,"DOCK_BRAKING"
            arrival=fits
        else:
            arrival=False
    if arrival:
        if abs(terminal_yaw)<yaw_tol:
            return (0.,0.),True,"WAITING"
        return (0.,float(np.clip(2.6*terminal_yaw,-wlim,wlim))),False,"ALIGNING"
    if base_ahead:
        # Steer the rolling axle along its tangent. The real base, payload,
        # endpoint and collision certificate above remain in base_link.
        book=dock_steering_path(book,base_ahead)
        pose=dock_center_from_base(pose,book[0][2],base_ahead)
        twist=(twist[0],twist[1]-base_ahead*twist[2],twist[2])
        remaining,curvature,side,error,_,_=dock_projection(book,pose)
    if (base_ahead and handover and remaining<tol and abs(terminal_yaw)<yaw_tol and
            terminal_alignment is not None and terminal_alignment()):
        # The rolling axle can reach its endpoint while base_link is still
        # completing the last tangent. Retain this dock lease for that yaw.
        brake_time=1/15+.225*abs(twist[2])/wlim
        omega=float(np.clip(2.6*(terminal_yaw-brake_time*twist[2]),-wlim,wlim))
        return (0.,omega),False,"DOCK_ALIGNING"
    if remaining<1e-6:
        return (0.,0.),False,"FORWARD_EDGE_REPLAN"
    speed=min(vlim,1.25*remaining,.7*wlim/max(1e-8,abs(curvature)))
    desired=error+math.atan2(direction*side,.18)
    speed*=max(0.,1.-(desired/.5)**2)
    # The measured reset can be behind the first cell centre by part of one
    # cell. Acquire that tangent before spending any of its reserved curvature.
    x0,y0,h0=book[0]
    started=direction*((pose[0]-x0)*math.cos(h0)+(pose[1]-y0)*math.sin(h0))>=0.
    progress_speed=max(0.,direction*(twist[0]*math.cos(error)+twist[1]*math.sin(error)))
    feedforward=curvature*min(vlim,progress_speed) if started else 0.
    omega=float(np.clip(feedforward+2.6*desired,-wlim,wlim))
    if base_ahead and handover:
        along,_=dock_offsets(book[0],book[-1])
        travelled=(pose[0]-x0)*math.cos(h0)+(pose[1]-y0)*math.sin(h0)
        if travelled/along>.5:
            # The second half returns to the terminal tangent. Brake measured
            # yaw before it crosses that heading, even if lateral slip still
            # points the cross-track loop towards more rotation.
            turn_sign=math.copysign(1.,curvature)
            brake_time=1/15+.225*abs(twist[2])/wlim
            endpoint_omega=2.6*(terminal_yaw-brake_time*twist[2])
            omega=turn_sign*min(turn_sign*omega,turn_sign*float(np.clip(endpoint_omega,-wlim,wlim)))
    return (direction*speed,omega),False,"DOCK_CONNECTOR"


def straight_feedback(a,b,pose,body_vertices):
    """Whole-body displacement relative to the nearest pose on the finite edge."""
    c,s=math.cos(a[2]),math.sin(a[2])
    length=(b[0]-a[0])*c+(b[1]-a[1])*s
    measured=(pose[0]-a[0])*c+(pose[1]-a[1])*s
    along=max(min(0.,length),min(max(0.,length),measured))
    offset=np.array([a[0]+along*c-pose[0],a[1]+along*s-pose[1]])
    dc,ds=c-math.cos(pose[2]),s-math.sin(pose[2])
    deviation=offset+np.asarray(body_vertices)@np.array([[dc,ds],[-ds,dc]])
    return float(np.max(np.abs(deviation))),float(np.max(np.abs(offset)))


def line_sections(envelopes,robot,cargo,heading,distance):
    """Half spaces of the same finite, padded body extrusions reserved by CBS."""
    from local_geometry import TRAVEL_PADDING
    full=envelopes.padded_hull(robot,cargo,0.)[0]
    low=envelopes.loaded_hulls.get((robot,cargo))
    if low is None:
        lo,hi=envelopes.low[robot]
        if cargo and len(cargo)==8:
            lo,hi=np.minimum(lo,cargo[4:6]),np.maximum(hi,cargo[6:8])
        low=np.array([(x,y) for x in (lo[0],hi[0]) for y in (lo[1],hi[1])])
    shapes=[full,low,*[section for section in envelopes.table_sections.get((robot,cargo),()) if len(section)]]
    return _line_sections(tuple(np.asarray(shape,np.float64).tobytes() for shape in shapes),
                          heading,distance,tuple(map(tuple,envelopes.m.map.grid.axes)),TRAVEL_PADDING)


@lru_cache(maxsize=512)
def _line_sections(shapes,heading,distance,axes,hard_padding):
    from scipy.spatial import ConvexHull
    square=hard_padding*np.array([[-1,-1],[-1,1],[1,-1],[1,1]])
    c,s=math.cos(heading),math.sin(heading)
    rotation=np.array([[c,s],[-s,c]])
    grid_axes=np.array(axes)
    result=[]
    for shape in shapes:
        padded=(np.frombuffer(shape).reshape(-1,1,2)+square).reshape(-1,2)
        local=padded[ConvexHull(padded).vertices]
        world=local@rotation
        swept=np.vstack((world,world+distance*rotation[0]))
        # A Minkowski sum with a square adds its two coordinate normals.
        # Check in both the furniture frame and the rotated raster frame.
        normals=np.vstack((ConvexHull(swept).equations[:,:2],np.eye(2),grid_axes))
        projected=swept@normals.T
        scale=np.minimum(np.abs(normals).sum(axis=1),np.abs(normals@grid_axes.T).sum(axis=1))
        result.append((local,normals,projected.min(axis=0),projected.max(axis=0),scale))
    return result


def line_lease_error(envelopes,robot,cargo,a,b,pose):
    """Smallest square tracking margin that contains every measured clearance hull."""
    direction=np.array([math.cos(a[2]),math.sin(a[2])])
    distance=round(float((np.asarray(b[:2])-a[:2])@direction),8)
    c,s=math.cos(pose[2]),math.sin(pose[2])
    rotation=np.array([[c,s],[-s,c]])
    offset=np.subtract(pose[:2],a[:2])
    error=0.
    for local,normals,low,high,scale in line_sections(envelopes,robot,cargo,a[2],distance):
        actual=(local@rotation+offset)@normals.T
        excess=np.maximum(actual.max(axis=0)-high,low-actual.min(axis=0))
        error=max(error,float(np.max(excess/scale)))
    return error


def dock_lease_error(envelopes,robot,cargo,book,pose,upper):
    """Test all height bands together at a single collision-certified docking sample."""
    padded=envelopes.padded_hull(robot,cargo,.032)[0]
    points=np.asarray(book)
    def rotated_bounds(angles):
        c,s=np.cos(angles)[:,None],np.sin(angles)[:,None]
        x=c*padded[:,0]-s*padded[:,1]
        y=s*padded[:,0]+c*padded[:,1]
        return np.stack((x.min(axis=1),y.min(axis=1)),axis=1),np.stack((x.max(axis=1),y.max(axis=1)),axis=1)
    low,high=rotated_bounds(points[:,2])
    actual_low,actual_high=rotated_bounds(np.array([pose[2]]))
    offset=np.array(pose[:2])-points[:,:2]
    # World-axis bounds of the padded full-body hull give a cheap lower bound.
    lower=np.maximum(low-actual_low-offset,actual_high+offset-high).max(axis=1)
    for k in np.argsort(lower):
        if lower[k]>=upper: break
        reference=book[k]
        upper=min(upper,line_lease_error(envelopes,robot,cargo,reference,reference,pose))
    return upper


def dock_alignment_fits(envelopes,robot,segment,pose,twist,terminal,handover,tracking):
    """Prove coasting and completing the endpoint yaw inside its last booked footprint."""
    from local_geometry import TRAVEL_PADDING
    cargo=envelopes.cargo[robot]
    reach=np.linalg.norm(envelopes.padded_hull(robot,cargo,TRAVEL_PADDING)[0],axis=1).max()
    v,side,w=twist
    lever=segment.base_ahead_m
    coast=envelopes.braking_path(robot,pose,v,w,segment)
    horizon=envelopes.m.cfg["sensor_timeout_s"]+1/15+.225*abs(w)/envelopes.m.geometry[robot]["angular_limit_rad_s"]
    # For the section between two coast samples, bound both the axle's linear
    # travel and the rotation of every padded vertex about the rolling axle.
    from local_geometry import SERVICE_DECEL
    horizon=max(horizon,envelopes.m.cfg["sensor_timeout_s"]+1/15+.5*abs(v)/SERVICE_DECEL[robot])
    uncertainty=abs(side-lever*w)*horizon+(abs(v)+(reach+abs(lever))*abs(w))*horizon/(2*(len(coast)-1))
    next_pose,next_budget=handover
    grid=envelopes.m.navigation_grid
    for x,y,h in coast:
        turn=math.remainder(terminal[2]-h,2*math.pi)
        angles=np.linspace(h,h+turn,len(coast))
        allowance=tracking-uncertainty-(reach+abs(lever))*abs(turn)/(2*(len(angles)-1))
        for angle in angles:
            sample=(x+lever*(math.cos(angle)-math.cos(h)),y+lever*(math.sin(angle)-math.sin(h)),angle)
            if line_lease_error(envelopes,robot,cargo,terminal,terminal,sample)>allowance: return False
        dest_error=(np.subtract(sample[:2],terminal[:2])@grid.axes.T)
        if (np.max(np.abs(dest_error))+uncertainty>=grid.resolution/2 or
                line_lease_error(envelopes,robot,cargo,terminal,next_pose,sample)+uncertainty>next_budget):
            return False
    return True


def pivot_entry_pose(target,pose,hull,along_tolerance,half_cell,turn_tracking):
    """Measure a stopped handoff from the inbound tangent to the next swept pivot."""
    c,s=math.cos(target[2]),math.sin(target[2])
    dx,dy=pose[0]-target[0],pose[1]-target[1]
    return (abs(dx*c+dy*s)<along_tolerance and abs(-dx*s+dy*c)<half_cell
            and straight_feedback(target,target,pose,hull)[0]<=turn_tracking)


def follow(a,b,pose,axle,segment,limits,tol,yaw_tol,through,tracking,twist,body_vertices,
           grid_line=False,handover=None,pivot_entry=None,line_error=None,dock_error=None,handover_braked=None,
           terminal_line=None,terminal_alignment=None):
    turn,radius=segment[:2]
    if isinstance(segment,DockShift):
        return follow_dock(samples(a,b,axle,segment),pose,math.copysign(1.,radius),
                           limits,tol,yaw_tol,tracking,body_vertices,twist,pivot_entry,handover,dock_error,
                           getattr(segment,"base_ahead_m",0.),line_error,handover_braked,terminal_alignment)
    yaw_correction=.35
    if grid_line and not turn and radius:
        deviation,offset=straight_feedback(a,b,pose,body_vertices)
        if deviation>tracking and (line_error is None or line_error(a,b)>tracking):
            return (0.,0.),False,"FORWARD_EDGE_REPLAN"
        # Steer only as far as the certified swept-body allowance permits.
        reach=float(np.linalg.norm(body_vertices,axis=1).max())
        yaw_correction=min(yaw_correction,.8*max(0.,tracking-offset)/max(reach,1e-8))
    x,y,h=pose
    dx,dy=b[0]-x,b[1]-y
    dist=math.hypot(dx,dy)
    error=math.remainder(b[2]-h,2*math.pi)
    entry_ready=True
    if handover:
        next_pose,next_budget=handover
        entry_ready=(straight_feedback(b,next_pose,pose,body_vertices)[0]<=next_budget
                     or (line_error is not None and line_error(b,next_pose)<=next_budget))
    arrival=dist<tol if pivot_entry is None else pivot_entry
    if arrival and abs(error)<yaw_tol and entry_ready:
        return (0.,0.),True,"WAITING"
    if not turn and abs(radius)<1e-6:
        return (0.,0.),False,"FORWARD_EDGE_REPLAN"
    vlim,wlim=limits
    if turn:
        book=samples(a,b,axle,segment)
        sign=math.copysign(1.,turn)
        # Compare corresponding hull vertices in map coordinates. Summing a
        # scalar yaw radius with translation double-counts perpendicular errors.
        points=np.asarray(book)
        vertices=np.asarray(body_vertices)
        c,s=np.cos(points[:,2]),np.sin(points[:,2])
        dc,ds=c-math.cos(h),s-math.sin(h)
        exs=(points[:,0]-x)[:,None]+dc[:,None]*vertices[:,0]-ds[:,None]*vertices[:,1]
        eys=(points[:,1]-y)[:,None]+ds[:,None]*vertices[:,0]+dc[:,None]*vertices[:,1]
        deviations=np.maximum(np.abs(exs).max(axis=1),np.abs(eys).max(axis=1))
        k=int(np.argmin(deviations))
        target=book[k]
        if deviations[k]>tracking or sign*error < -.045:
            return (0.,0.),False,"FORWARD_EDGE_REPLAN"
        remaining_at_start=(a[0]-x)*math.cos(a[2])+(a[1]-y)*math.sin(a[2])
        yaw_at_start=math.remainder(a[2]-h,2*math.pi)
        if k<4 and remaining_at_start>.006 and abs(yaw_at_start)<.10:
            return (min(.07,2.*remaining_at_start),2.*yaw_at_start),False,"MOVING"
        ex,ey=target[0]-x,target[1]-y
        along=ex*math.cos(h)+ey*math.sin(h)
        cross=-ex*math.sin(h)+ey*math.cos(h)
        omega=sign*min(wlim,.35,2.4*max(0.,sign*error))
        if radius:
            omega=sign*min(abs(omega),vlim/radius)
        if radius>=.16 and abs(error)>.025:
            # Control the booked circle using measured longitudinal AND lateral
            # velocity of its axle. Only wheel speed and yaw rate are actuated.
            c,s=math.cos(h),math.sin(h)
            ca,sa=math.cos(a[2]),math.sin(a[2])
            cx=a[0]+axle*ca-sign*radius*sa
            cy=a[1]+axle*sa+sign*radius*ca
            rx,ry=x+axle*c-cx,y+axle*s-cy
            radial=math.hypot(rx,ry)-radius
            tangent=math.atan2(ry,rx)+sign*math.pi/2
            actual_v,side,measured_w=twist
            speed=min(vlim,abs(omega)*radius)
            slip=math.atan2(side+axle*measured_w,max(.045,actual_v,speed))
            correction=sign*math.atan2(radial,max(.10,radius*.38))-slip
            desired=math.remainder(tangent-h,2*math.pi)+max(-.35,min(.35,correction))
            wheel_yaw=sign*max(0.,min(wlim,.5,2.4*abs(error),sign*(omega+2.8*desired)))
            # Slow physical progress if it is outrunning the turn. Do not
            # consume an unbooked cell during yaw acquisition.
            speed=min(speed,max(0.,radius*max(sign*measured_w,.10)+1.8*along))
            return (speed,wheel_yaw),False,"TURNING"
        if abs(error)<.025:
            c,s=math.cos(b[2]),math.sin(b[2])
            ahead,side=dx*c+dy*s,-dx*s+dy*c
            if ahead<=0. or abs(side)>tracking: return (0.,0.),False,"FORWARD_EDGE_REPLAN"
            heading=error+max(-.25,min(.25,math.atan2(side,max(.07,ahead))))
            return (min(.08,1.5*ahead),max(-.22,min(.22,2.5*heading))),False,"MOVING"
        # Close the longitudinal loop on the *measured base*, including skid
        # displacement during a pivot. A shortfall is recovered by driving
        # forward before consuming more of the reserved angular interval.
        desired=radius*abs(omega)+omega*cross+2.5*(along-sign*.45*cross)
        if along>.035 and abs(along)>abs(cross):
            omega*=max(.15,1.-along/tracking)
        return (min(vlim,max(0.,desired)),omega),False,"TURNING"
    c,s=math.cos(b[2]),math.sin(b[2])
    direction=math.copysign(1.,radius)
    remaining=direction*(dx*c+dy*s)
    cross=-dx*s+dy*c
    if handover and entry_ready and abs(remaining)<tol and abs(error)<yaw_tol:
        return (0.,0.),True,"RESERVED_STRAIGHT_HANDOVER"
    if handover and abs(remaining)<tol and not entry_ready and abs(cross)<next_budget:
        # Finish yaw and approach the seam from within the wider edge. A
        # rectangular vehicle may fit the next edge only after both settle.
        speed=direction*min(vlim,1.25*max(0.,remaining))
        return (speed,max(-wlim,min(wlim,2.6*error))),False,"ALIGNING"
    if arrival and entry_ready:
        return (0.,max(-wlim,min(wlim,2.6*error))),False,"ALIGNING"
    if remaining<0:
        if through and entry_ready and abs(cross)<tol and abs(error)<yaw_tol: return (0.,0.),True,"WAITING"
        return (0.,0.),False,"FORWARD_EDGE_REPLAN"
    if abs(cross)>tracking: return (0.,0.),False,"FORWARD_EDGE_REPLAN"
    # At negative longitudinal speed a positive yaw correction moves the base
    # to its right. Keep the original nose orientation throughout the edge.
    heading=error+direction*max(-yaw_correction,min(yaw_correction,math.atan2(cross,max(.12,remaining))))
    if terminal_line is not None:
        goal,pivot,cell,position_limit,angle_limit=terminal_line
        gx,gy=goal[0]-x,goal[1]-y
        distance=gx*c+gy*s
        # During the final short translation a yaw change moves the rearward
        # base_link sideways around the rolling axle. Continuing to point at
        # a small cross-track error can displace the base away from its dock.
        projected_cross=-gx*s+gy*c+pivot*math.sin(error)
        leverage=distance-pivot
        needed=math.copysign(max(0.,abs(projected_cross)-position_limit/2),projected_cross)
        correction=needed*leverage/(leverage**2+cell**2)
        limit=min(yaw_correction,angle_limit/2)
        heading=error+max(-limit,min(limit,correction))
    speed=min(vlim,1.25*remaining) if not through else vlim
    speed*=max(0.,1.-(heading/.50)**2)
    return (direction*speed,max(-wlim,min(wlim,2.6*heading))),False,"MOVING"


def turn_cost(cells, quarter_cost):
    # Include the distance driven along the arc as well as the cost of yawing.
    # Counting a large quarter-circle as a single grid step rewards zigzags.
    return quarter_cost + math.ceil(abs(cells)*math.pi/2) + (quarter_cost//3 if cells<=1 else 0)


@lru_cache(maxsize=16)
def lattice_bound(m, robot, goal, quarter_cost):
    """Obstacle-relaxed shortest travel cost on this run's current grid and heading graph."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    grid=m.grid
    if getattr(m,"navigation_grid",None):
        free=~m.occupied_cells
        ny,nx=free.shape
        lower=(0,0)
    else:
        ox,oy=m.grid_origin
        mx,my,_=m.map.config["origin"]
        height,width=m.map.occupied.shape
        lower=np.ceil((np.array([mx,my])-[ox,oy])/grid).astype(int)
        upper=np.floor((np.array([mx+width*m.res,my+height*m.res])-[ox,oy])/grid).astype(int)
        ny,nx=(upper-lower+1)[::-1]
        iy,ix=np.mgrid[:ny,:nx]
        x=ox+(ix+lower[0])*grid
        y=oy+(iy+lower[1])*grid
        col=np.floor((x-mx)/m.res).astype(int)
        row=height-1-np.floor((y-my)/m.res).astype(int)
        inside=(col>=0)&(col<width)&(row>=0)&(row<height)
        free=inside.copy()
        free[inside]=m.map.occupied[row[inside],col[inside]]==0
        for cx,cy,w,d in m.walls:
            free&=(np.abs(x-cx)>w/2)|(np.abs(y-cy)>d/2)
    ids=np.full((ny,nx),-1,dtype=int)
    ys,xs=np.nonzero(free)
    ids[ys,xs]=np.arange(len(xs))
    edges=[]; targets=[]; weights=[]
    for h in range(4):
        choices=m.envelopes.neighbors(robot,(0,0,h))
        if robot==1 and getattr(m.envelopes,"initial_egress_origin",None) is not None:
            # The heuristic uses a translation-invariant, relaxed graph. A
            # legal retreat from a real dock will not be present at (0,0,h).
            fx,fy=((1,0),(0,1),(-1,0),(0,-1))[h]
            sign=-m.envelopes.arm_drive_sign[robot]
            choices=tuple(dict.fromkeys((*choices,(sign*fx,sign*fy,h))))
        for dx,dy,next_h in choices:
            if (dx,dy,next_h)==(0,0,h):continue
            u,v=xs+dx,ys+dy
            mask=(u>=0)&(u<nx)&(v>=0)&(v<ny)
            src=ids[ys[mask],xs[mask]]
            dest=ids[v[mask],u[mask]]
            valid=dest>=0
            edges.append(dest[valid]*4+next_h)
            targets.append(src[valid]*4+h)
            price=1
            if next_h!=h:
                sign=1 if (next_h-h)%4==1 else -1
                fx,fy=((1,0),(0,1),(-1,0),(0,-1))[h]
                cells=dx*fx+dy*fy-round(m.envelopes.drive_axle(robot,sign)/m.grid)
                price+=turn_cost(cells,quarter_cost)
            weights.append(np.full(np.count_nonzero(valid),price))
    size=len(xs)*4
    graph=coo_matrix((np.concatenate(weights),(np.concatenate(edges),np.concatenate(targets))),
                     shape=(size,size)).tocsr()
    gx,gy=goal[0]-lower[0],goal[1]-lower[1]
    if not (0<=gx<nx and 0<=gy<ny and free[gy,gx]): return {}
    costs=dijkstra(graph,indices=4*ids[gy,gx]+goal[2],directed=True)
    return {(int(x+lower[0]),int(y+lower[1]),h):costs[k*4+h]
            for k,(x,y) in enumerate(zip(xs,ys)) for h in range(4)}
