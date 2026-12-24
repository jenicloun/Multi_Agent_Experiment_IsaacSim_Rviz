"""Transfer a reserved edge to an earlier slot after verifying every overlapping peer reservation."""
import math
from planner import NAMES

def advance(core,now,poses,reached):
    core.advance_blocks.clear()
    if reached.count(True)!=1 or core.retained or core.temp_holds or core.resource_wait:
        return False
    m=core.m
    i=reached.index(True)
    peer=1-i
    j=core.slot
    path=core.plan[i]
    if i in m.holds or j+2>=len(path):
        return False
    start=path[j+1]
    k=j+1
    while k+1<len(path) and path[k+1]==start:
        k+=1
    if k+1>=len(path):
        return False
    end=path[k+1]
    p=poses[i]
    drift=math.dist(p[:2],start[:2])
    yaw_drift=abs(math.remainder(p[2]-start[2],2*math.pi))
    extra=0.
    if drift>.03 or yaw_drift>.11:
        # The through-follower can legitimately hand over before it is centered.
        # Certify the larger measured tube for a pending straight action. Never
        # use this as the arrival tolerance of a pickup or unloading dock.
        if start[2]!=end[2] or start[:2]==end[:2] or m.dynamic: return False
        dx,dy=end[0]-start[0],end[1]-start[1]
        if dx*(end[0]-p[0])+dy*(end[1]-p[1])<=0: return False
        from local_geometry import extent
        lo,hi=extent(m.models[i],m.envelopes.cargo[i])
        radius=math.hypot(max(abs(lo[0]),abs(hi[0])),max(abs(lo[1]),abs(hi[1])))
        extra=drift+2*radius*math.sin(yaw_drift/2)
        if extra>=m.cfg["tracking_margin_m"]: return False
        n=max(1,math.ceil(math.hypot(dx,dy)/(m.res/2)))
        if not all(m.envelopes.valid(i,start[0]+dx*j/n,start[1]+dy*j/n,start[2],.032+extra,
                                     m.envelopes.cargo[i]) for j in range(n+1)): return False
    other=core.plan[peer]
    def edge(t):
        return (other[min(t,len(other)-1)],other[min(t+1,len(other)-1)])
    def overlaps(candidate,occupied):
        return m.envelopes.clash((candidate,occupied) if i==0 else (occupied,candidate),tracking=extra)
    moving=(start,end)
    # Only the jointly booked edges can grant motion. A staged goal is
    # occupied indefinitely at its last booked pose. A possible future dock
    # approach obtains its own CBS revision when the task actually requests it.
    def snap(q):
        return m.snap(q[0],q[1],math.degrees(q[2]))
    def rejected(candidate,occupied,t,kind):
        pair=[candidate,occupied] if i==0 else [occupied,candidate]
        core.advance_blocks[i]=dict(kind=kind,peer=NAMES[peer],epoch=core.epoch,slot=j,blocked_slot=t,
            conflict_edges_map=pair,clearance_extra_m=extra,
            cells=[[snap(p) for p in segment] for segment in pair],
            blocked_interval_s=[float(core.times[min(t+h,len(core.times)-1)]) for h in (0,1)])
        return False
    for occupied,kind in (((poses[peer],poses[peer]),"measured_occupancy"),(edge(j),"current_edge")):
        if overlaps(moving,occupied): return rejected(moving,occupied,j,kind)
    for t in range(j+1,k+1):
        if overlaps((end,end),edge(t)): return rejected((end,end),edge(t),t,"future_edge")
    if (not m.envelopes.observed_clear(i,*moving) or
            not m.envelopes.sweep(i,snap(start),snap(end),m.envelopes.cargo[i])):
        return False
    updated=[list(p) for p in core.plan]
    updated[i][j:k+2]=[start]+[end]*(k+1-j)
    # This revision is published as one path. Preserve continuity at its
    # measured handover, including the edge immediately before the active slot.
    if m.envelopes.cell_grid and j and m.envelopes.forward_segment(i,updated[i][j-1],start) is None:
        return False
    # The planner reserves the last pose indefinitely. A duplicate terminal WAIT
    # would make the follower use transit tolerances at the actual unloading dock.
    while len(updated[i])>j+2 and updated[i][-1]==updated[i][-2]:
        updated[i].pop()
    # Certify the replacement timetable, including the stationary tails.
    # The joint clock moves below. Later slots never run on separate clocks.
    for t in range(j,max(map(len,updated))):
        pair=[(p[min(t,len(p)-1)],p[min(t+1,len(p)-1)]) for p in updated]
        if m.envelopes.clash(pair,tracking=extra if t<=k else 0.):
            return rejected(pair[i],pair[peer],t,"joint_schedule")
    core.plan=updated
    required=(m.cfg["slot_s"] if start[2]!=end[2] else
              16.+1.65*math.dist(start[:2],end[:2])/m.geometry[i]["linear_limit_m_s"])
    extra=max(0.,now+required-core.times[j+1])
    core.times[j+1:]+=extra
    core.durations[j]+=extra
    core.progress[i]=None
    core.settled_edges.pop(i,None)
    core.followers[i].key=None
    core.history.append(dict(epoch=core.epoch,paths=updated,times=core.times.tolist(),nodes=0,early=NAMES[i],slot=j))
    from route_contract import record_route_geometry
    record_route_geometry(core.history[-1],m.envelopes,core.slot)
    core.event(now,"ADVANCE_SAFE_EDGE "+NAMES[i]+" slot="+str(j))
    return True
