"""Time the checked differential-drive sweeps, including their measured release dependencies."""
from dataclasses import replace
import numpy as np
from local_geometry import SERVICE_DECEL


def booked_curve_speeds(m,i,route):
    """Look ahead over the measured braking distance on each archived drive."""
    if not any(b.reference for b in route): return route
    if any("vertex" in b.reference for b in route):
        # No dock-curve caps. The follower brakes against the next booked
        # stop, irrespective of the number of raster faces left to cross.
        return [replace(b,speed_limit=.70*m.geometry[i]["linear_limit_m_s"]) for b in route]
    nominal=.70*m.geometry[i]["linear_limit_m_s"]
    yaw_limit=.40*m.turn_speed(i)
    distance=nominal*(m.cfg["sensor_timeout_s"]+1/15)+nominal**2/(2*SERVICE_DECEL[i])
    lengths=[]
    caps=[]
    for b in route:
        p=b.poses
        axle=p[:,:2]+m.envelopes.pivots[i]*np.column_stack((np.cos(p[:,2]),np.sin(p[:,2])))
        ds=np.linalg.norm(np.diff(axle,axis=0),axis=1)
        yaw=np.abs(np.diff(np.unwrap(p[:,2])))
        turn=yaw>1e-5
        lengths.append(ds.sum())
        caps.append(min(nominal,.085,float(np.min(yaw_limit*ds[turn]/yaw[turn])))
                    if b.gear and b.reference and np.any(turn) else nominal)
    # A raster boundary can leave only millimetres in the final dock block.
    # Limit the incoming loaded drive while it still has stopping distance.
    delay=m.cfg["sensor_timeout_s"]+1/15
    decel=SERVICE_DECEL[i]
    remaining=None
    for k in reversed(range(len(route))):
        b=route[k]
        if b.arrival:
            remaining=0. if b.arrival in ("husky_final","jackal_final") else None
        elif k+1<len(route) and b.gear!=route[k+1].gear:
            remaining=None
        if remaining is None or not b.gear: continue
        # The terminal block also has position feedback to brake inside it.
        # Its predecessor must already be able to stop in the remaining tail.
        room=max(remaining,lengths[k] if b.arrival else 0.,m.cfg["goal_tolerance_m"]/2)
        stop_speed=2*room/(delay+np.sqrt(delay**2+2*room/decel))
        caps[k]=min(caps[k],stop_speed)
        remaining+=lengths[k]
    result=[]
    for k,b in enumerate(route):
        cap=caps[k]
        covered=0.
        for j in range(k+1,len(route)):
            if not b.gear or b.gear!=route[j].gear or covered>=distance: break
            cap=min(cap,caps[j])
            covered+=lengths[j]
        result.append(replace(b,speed_limit=max(cap,1e-5)))
    return result


def travel_seconds(m,i,b):
    p=b.poses
    yaw=np.abs((np.diff(p[:,2])+np.pi)%(2*np.pi)-np.pi)
    lever=m.envelopes.pivots[i]
    axle=p[:,:2]+lever*np.column_stack((np.cos(p[:,2]),np.sin(p[:,2])))
    length=np.linalg.norm(np.diff(axle,axis=0),axis=1)
    linear=min(.70*m.geometry[i]["linear_limit_m_s"],b.speed_limit)
    angular=(.56 if b.gear else .62)*m.turn_speed(i)
    time=np.maximum(length/linear if b.gear else 0.,yaw/angular).sum()
    # The control advances a reservation only on a measured four-physics-step tick.
    stop_time=0.
    if b.vertex_stop:
        # Linear and angular feedback both taper from cruise to zero.
        peak,gain,tol=(linear,2.,.0018) if b.gear else (angular,2.1,.006)
        stop_time=max(0.,np.log(peak/(gain*tol))-1)/gain+2/15
    return max(float(time),1/15)+1/15+stop_time


def profile(blocks,schedule,gates,seconds,epoch):
    """Minimize stationary time at real CBS conflicts without delaying either
    robot's earliest dock arrival. Control speed changes along continuous runs."""
    from scipy.optimize import linprog
    from scipy.sparse import lil_matrix
    counts=list(map(len,blocks))
    total=sum(counts)
    offsets=(0,counts[0])
    earliest=[[0.]*(n+1) for n in counts]
    for t in range(1,max(map(len,schedule))):
        for i,row in enumerate(schedule):
            if t>=len(row) or row[t]==row[t-1]: continue
            k=row[t-1]
            earliest[i][k+1]=max(earliest[i][k],earliest[1-i][gates[i][k]])+seconds[i][k]
    # Variables per block are finish, extra time in translation, stationary
    # wait, and absolute change in travel-time multiplier between neighbours.
    eq=lil_matrix((total,4*total))
    ine=lil_matrix((3*total,4*total))
    rhs=np.zeros(3*total)
    d=np.concatenate(seconds)
    bounds=[(0.,None)]*(4*total)
    for i,route in enumerate(blocks):
        for k,b in enumerate(route):
            j=offsets[i]+k
            eq[j,j]=1.
            if k: eq[j,j-1]=-1.
            eq[j,total+j]=eq[j,2*total+j]=-1.
            g=gates[i][k]
            if g:
                ine[3*j,offsets[1-i]+g-1]=1.
                ine[3*j,j]=-1.
                ine[3*j,total+j]=1.
                rhs[3*j]=-d[j]
            bounds[total+j]=(0.,1.5*d[j] if b.gear else 0.)
            if k and b.gear and b.gear==route[k-1].gear:
                for row,sign in ((3*j+1,1.),(3*j+2,-1.)):
                    ine[row,total+j]=sign/d[j]
                    ine[row,total+j-1]=-sign/d[j-1]
                    ine[row,3*total+j]=-1.
        bounds[offsets[i]+counts[i]-1]=(0.,earliest[i][-1]+1e-7)
    objective=np.concatenate((np.zeros(total),np.full(total,.025),np.ones(total),np.full(total,.25)))
    solved=linprog(objective,A_eq=eq.tocsr(),b_eq=d,A_ub=ine.tocsr(),b_ub=rhs,bounds=bounds,method="highs")
    if not solved.success: raise ValueError("CBS 예약 시간 배분 실패 "+solved.message)
    ends,extra,wait,change=np.split(solved.x,4)
    starts=ends-d-extra
    scales=d/(d+extra)
    windows=[list(zip(starts[j:j+n]+epoch,ends[j:j+n]+epoch)) for j,n in zip(offsets,counts)]
    return windows,[scales[j:j+n] for j,n in zip(offsets,counts)]
