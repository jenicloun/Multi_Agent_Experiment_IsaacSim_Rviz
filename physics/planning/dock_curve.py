"""Reversible quarter-ellipse Bézier dock connectors for skid-drive chassis."""
import math
from functools import lru_cache


def curved(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    turn=abs(math.remainder(a[2]-b[2],2*math.pi))
    if turn<.002:
        c,s=math.cos(a[2]),math.sin(a[2])
        return abs(dx*c+dy*s)>.20 and abs(dy*c-dx*s)>.09
    return abs(turn-math.pi/2)<.002 and abs(dx)>.20 and abs(dy)>.09


def sample(a,b,t,pivot):
    if abs(math.remainder(b[2]-a[2],2*math.pi))<.002:
        # Two forward-facing berths at the same table. Both axle tangents
        # follow the long face normal; a cubic lateral shift joins them.
        dx,dy=b[0]-a[0],b[1]-a[1]
        c,s=math.cos(a[2]),math.sin(a[2])
        along,lateral=dx*c+dy*s,dy*c-dx*s
        u=t*t*(3-2*t)
        heading=a[2]+math.atan(6*lateral*t*(1-t)/along)
        x=a[0]+(pivot+along*t)*c-lateral*u*s
        y=a[1]+(pivot+along*t)*s+lateral*u*c
        return x-pivot*math.cos(heading),y-pivot*math.sin(heading),heading
    # Always construct outwards, horizontal at the dock and vertical at the turning aisle.
    if a[1]>b[1]:
        return sample(b,a,1-t,pivot)
    k=.55228475
    ax,ay=a[0]+pivot*math.cos(a[2]),a[1]+pivot*math.sin(a[2])
    bx,by=b[0]+pivot*math.cos(b[2]),b[1]+pivot*math.sin(b[2])
    dx,dy=bx-ax,by-ay
    u=1-t
    x=3*u*u*t*k+3*u*t*t+t**3
    y=3*u*t*t*(1-k)+t**3
    vx=dx*(u*u*k+2*u*t*(1-k))
    vy=dy*(2*u*t*(1-k)+t*t*k)
    heading=math.atan2(-vy,-vx)
    return ax+dx*x-pivot*math.cos(heading),ay+dy*y-pivot*math.sin(heading),heading


@lru_cache(maxsize=1024)
def trace(a,b,pivot):
    return tuple(sample(a,b,j/64,pivot) for j in range(65))


def curve_speed_limits(a,b,vmax,wmax):
    """Translation and curvature caps of the controller used for this geometry."""
    same_face=abs(math.remainder(b[2]-a[2],2*math.pi))<.002
    if a[1]>b[1] or same_face:
        return min(vmax,.08),.30
    return min(vmax,.085),.54*wmax


def follow(a,b,p,vmax,wmax,pivot):
    linear_cap,curve_rate=curve_speed_limits(a,b,vmax,wmax)
    points=trace(tuple(a),tuple(b),pivot)
    def axle(pose):
        return (pose[0]+pivot*math.cos(pose[2]),pose[1]+pivot*math.sin(pose[2]))
    axle_pos=axle(p)
    j=min(range(len(points)),key=lambda i:math.dist(axle_pos,axle(points[i])))
    distance=math.dist(axle_pos,axle(b))
    terminal_error=math.remainder(b[2]-p[2],2*math.pi)
    same_face=abs(math.remainder(b[2]-a[2],2*math.pi))<.002
    if a[1]>b[1] or same_face:
        # Follow the axle path into the dock. Pursuit of a spatial lookahead
        # gives forward progress even when skid puts position ahead of heading.
        if j>=61 and distance<.027: return None
        k=min(64,j+1)
        while k<64 and math.dist(axle(points[j]),axle(points[k]))<.085: k+=1
        target=axle(points[k])
        dx,dy=target[0]-axle_pos[0],target[1]-axle_pos[1]
        reverse=same_face and (b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])<0.
        bearing=math.atan2(dy,dx)+(math.pi if reverse else 0.)
        error=math.remainder(bearing-p[2],2*math.pi)
        if same_face and j>=59:
            along=(dx*math.cos(b[2])+dy*math.sin(b[2]))*(-1. if reverse else 1.)
            if along<=.012: return None
        if k==64 and abs(error)>1.6 and distance<.06: return None
        curvature=2*math.sin(error)/max(.025,math.hypot(dx,dy))
        speed=min(linear_cap,curve_rate/max(.01,abs(curvature)),1.15*distance)*max(0.,math.cos(error))
        yaw=math.copysign(.26,error) if abs(error)>1.5 else curvature*speed+1.2*error
        return (-speed if reverse else speed),max(-min(.32,wmax),min(.32,wmax,yaw))
    if j>=56:
        goal=axle(b)
        # The terminal tangent points opposite the nose on this reverse edge.
        # Once the axle crosses its end plane, the lookahead cannot advance;
        # continued reverse input then drives a loaded skid base out of the tube.
        remaining=(axle_pos[0]-goal[0])*math.cos(b[2])+(axle_pos[1]-goal[1])*math.sin(b[2])
        if remaining<=.012 or distance<.025 or distance<.075 and abs(terminal_error)<.28:
            return None
    k=min(64,j+1)
    while k<64 and math.dist(axle(points[j]),axle(points[k]))<.055: k+=1
    sign=-1 if a[1]<b[1] else 1
    goal=axle(points[k])
    dx,dy=goal[0]-axle_pos[0],goal[1]-axle_pos[1]
    cross=-math.sin(points[j][2])*dx+math.cos(points[j][2])*dy
    heading=points[j][2]+sign*max(-.30,min(.30,math.atan2(cross,.10)))
    error=math.remainder(heading-p[2],2*math.pi)
    # Anticipate the tight end of the ellipse. A fixed linear speed here can ask
    # the loaded skid base for several rad/s despite a 0.45 rad/s chassis limit.
    i0=min(62,j)
    curvatures=[]
    for idx in range(i0,min(64,max(i0+2,k+3))):
        ds=math.dist(axle(points[idx]),axle(points[idx+1]))
        curvatures.append(math.remainder(points[idx+1][2]-points[idx][2],2*math.pi)/max(.0001,ds))
    speed=min(linear_cap,curve_rate/max(.01,max(map(abs,curvatures))),max(.012,1.1*distance))
    speed*=max(0.,1-(abs(error)/.45)**2)
    if j>=62 and distance<.10:
        if abs(terminal_error)<=.23: return None
        return 0.,max(-.20,min(.20,2*terminal_error))
    yaw=curvatures[0]*speed+2.3*error
    return sign*speed,max(-wmax,min(wmax,yaw))
