"""CBS goal recovery for a stopped base in its goal cell but outside grasp tolerance."""
import math

from local_geometry import DOCK_HEADING_TOLERANCE


def reached(m,pose,goal,robot=None):
    if (m.snap(*pose[:2],math.degrees(pose[2]))!=goal or
            abs(math.remainder(pose[2]-m.angle(goal[2]),2*math.pi))>=DOCK_HEADING_TOLERANCE):
        return False
    tolerance=min(m.cfg["goal_tolerance_m"],m.grid/4)
    step=getattr(m,"navigation_step_edges",{}).get(robot)
    if step is None or step[1]!=goal:
        return math.dist(pose[:2],m.xy(goal))<tolerance

    # A one-cell drive ends at the longitudinal station within its reserved
    # row. The manipulation docking radius only applies to a later work goal.
    from forward_drive import line_lease_error,straight_feedback
    a,b=(m.grid_pose(q) for q in step)
    dx,dy=pose[0]-b[0],pose[1]-b[1]
    c,s=math.cos(b[2]),math.sin(b[2])
    if abs(dx*c+dy*s)>=tolerance or abs(-dx*s+dy*c)>=m.grid/2:
        return False
    env=m.envelopes
    cargo=env.cargo[robot]
    hull=env.padded_hull(robot,cargo,0.)[0]
    segment=env.forward_segment(robot,a,b)
    if segment is None: return False
    pad=env.authorized_padding(robot,segment,a,b,cargo)
    return (straight_feedback(a,b,pose,hull)[0]<=pad or
            line_lease_error(env,robot,cargo,a,b,pose)<=pad)


def reenter(m,i,goal,pose,forbidden,compatible,hold_after,last_change,excluded):
    """Find a cleared out-and-back on adjacent lattice edges, including peer timing."""
    from planner import DIR
    x,y,h=goal
    target=m.xy(goal)
    dx,dy=pose[0]-target[0],pose[1]-target[1]
    options=[]
    for heading in (h,(h+1)%4,(h-1)%4):
        facing=(x,y,heading)
        u,v=DIR[heading]
        if heading!=h and math.hypot(dx,dy)<min(m.grid/4,m.cfg["goal_tolerance_m"]):
            options.append((0.,(goal,facing,goal)))
        for sign in (1,-1):
            adjacent=x+sign*u,y+sign*v,heading
            path=(goal,adjacent,goal) if facing==goal else (goal,facing,adjacent,facing,goal)
            # Returning along the larger error component lets forward or reverse
            # wheel motion correct the offset. No unbooked lateral move is needed.
            error=dx*math.cos(m.angle(heading))+dy*math.sin(m.angle(heading))
            options.append((-abs(error),path))
    feasible=[]
    env=m.envelopes
    for priority,path in options:
        if path in excluded or not all(m.packing_step(i,a,b) for a,b in zip(path,path[1:])): continue
        # The real base must fit the initial booking, including its yaw error.
        a,b=(m.grid_pose(s) for s in path[:2])
        seg=env.forward_segment(i,a,b)
        if seg is None: continue
        hull=env.padded_hull(i,env.cargo[i],0.)[0]
        dc,ds=math.cos(pose[2])-math.cos(a[2]),math.sin(pose[2])-math.sin(a[2])
        deviation=max(max(abs(dx+dc*p[0]-ds*p[1]),abs(dy+ds*p[0]+dc*p[1])) for p in hull)
        if deviation>env.authorized_padding(i,seg,a,b,env.cargo[i]): continue
        latest=min(last_change,m.cfg["horizon"]-len(path)+1)
        for wait in range(max(0,hold_after-len(path)+1),latest+1):
            if wait and not m.packing_step(i,goal,goal): continue
            route=(goal,)*wait+path
            if all((t,s[:2],q[:2]) not in forbidden and compatible(t,s,q)
                   for t,(s,q) in enumerate(zip(route,route[1:]))):
                seconds=sum(env.edge_model(i,m.grid_pose(s),m.grid_pose(q))[1]
                            for s,q in zip(path,path[1:]))
                feasible.append(((wait,priority,seconds,route),list(route)))
                break
    return min(feasible)[1] if feasible else None
