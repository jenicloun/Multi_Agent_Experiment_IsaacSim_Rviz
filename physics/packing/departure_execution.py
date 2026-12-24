"""One-use arm-reverse departure for the Jackal's original table3 berth."""
import json
import math


def measured_cell(task):
    x,y,yaw=task.poses[1]
    return task.m.snap(x,y,math.degrees(yaw))


def record(task,event,**detail):
    state=task.table3_departure
    row=dict(event=event,robot=task.actor(1),sim_s=task.now,pose=list(task.poses[1]),
             cell=measured_cell(task),cursor=task.m.envelopes.initial_egress_cell,
             revision=len(task.core.history),slot=task.core.slot if task.core.plan else None,**detail)
    state["events"].append(row)
    state["cursor"]=row["cursor"]
    with (task.m.run/"table3_departure.jsonl").open("a") as stream:
        print(json.dumps(row),file=stream)


def open_first_trip(task,robot,dock,start):
    if (robot!=1 or dock!="jackal_direct" or task.table3_departure is not None
            or task.trial not in ("all","grid-route","grid-retreat","grid-turn-straight") or not task.m.envelopes.cell_grid
            or any(leg["robot"]==task.actor(1) for leg in task.legs)):
        return
    env=task.m.envelopes
    if (task.m.jobs[task.actor(1)]["start_dock"]!="table3" or start!=env.initial_egress_origin
            or not task.stopped(1)):
        return
    env.initial_egress_cell=start
    task.table3_departure=dict(origin=start,goal=dock,phase="retreat",last_edge=None,events=[])
    record(task,"opened")


def advance_cursor(task):
    state=task.table3_departure
    if not state or state["phase"]!="retreat" or state["last_edge"] is None: return
    end=state["last_edge"][1]
    if end!=measured_cell(task): return
    task.m.envelopes.initial_egress_cell=end
    state["last_edge"]=None
    record(task,"retreat_cell_reached")


def authorize_wheels(task,edge,command):
    """Check the live booking immediately before writing Jackal wheel targets."""
    env=task.m.envelopes
    state=task.table3_departure
    a,b=(task.m.snap(*p[:2],math.degrees(p[2])) for p in edge)
    if env.is_initial_retreat(1,a,b):
        if not state or state["phase"]!="retreat":
            raise ValueError("table3 첫 출발 후진 권한이 종료됨")
        if state["last_edge"]!=(a,b):
            advance_cursor(task)
            if a!=env.initial_egress_cell or a!=measured_cell(task):
                raise ValueError("table3 출발 후진 간선과 실측 출발 셀이 불일치")
            state["last_edge"]=(a,b)
            record(task,"retreat_edge",edge=[a,b],command=command)
        return
    if not state or state["phase"]!="retreat" or a==b: return
    advance_cursor(task)
    if state["last_edge"] is not None or a!=measured_cell(task):
        raise ValueError("table3 후진 셀 완료 피드백 없이 전환 시도")
    if state["events"] and any(row["event"]=="retreat_edge" for row in state["events"]) and a[:2]!=b[:2]:
        raise ValueError("table3 후진 뒤 회전 전에 팔 정면 주행 시도")
    env.initial_egress_cell=None
    state["phase"]="closed"
    record(task,"consumed",edge=[a,b],command=command)


def reject_unsettled_pivot(task,commands):
    """Let CBS choose the next retreat cell while the departure is still open."""
    state=task.table3_departure
    if not state or state["phase"]!="retreat" or not task.core.plan or not commands[1][1]:
        return commands
    route=task.core.plan[1]
    slot=task.core.slot
    if slot+1>=len(route) or route[slot][:2]!=route[slot+1][:2] or route[slot]==route[slot+1]:
        return commands
    m=task.m
    env=m.envelopes
    cell=m.snap(*route[slot][:2],math.degrees(route[slot][2]))
    pose=task.poses[1]
    dx,dy=pose[0]-route[slot][0],pose[1]-route[slot][1]
    c,s=math.cos(route[slot][2]),math.sin(route[slot][2])
    along,cross=dx*c+dy*s,-dx*s+dy*c
    tolerance=m.grid/8
    if max(abs(along),abs(cross))<=tolerance: return commands
    advance_cursor(task)
    if cell!=env.initial_egress_cell or measured_cell(task)!=cell:
        raise ValueError("회전 전 제동 피드백 셀 불일치")
    env.initial_egress_rejected|=frozenset((cell,))
    record(task,"pivot_entry_rejected",turn_cell=cell,along_m=along,cross_m=cross,tolerance_m=tolerance)
    task.rigs[1].park(True)
    task.core.stop(task.now,"TABLE3_PIVOT_ENTRY_REJECTED",1)
    return ((0.,0.),(0.,0.))


def brake_before_pivot(task,commands):
    """Brake only when the full mission controller would issue its first accepted pivot."""
    if (not task.core.plan or not task.table3_departure or task.table3_departure["phase"]!="retreat"
            or not commands[1][1]):
        return commands
    route=task.core.plan[1]
    slot=task.core.slot
    if slot+1>=len(route) or route[slot][:2]!=route[slot+1][:2] or route[slot]==route[slot+1]:
        return commands
    state=task.table3_departure
    leg=task.active_legs.get(1)
    if not leg or commands[1][0]: raise ValueError("활성 주행의 제자리 회전 명령이 아닙니다")
    m=task.m
    a,b=(m.snap(*p[:2],math.degrees(p[2])) for p in route[slot:slot+2])
    last_retreat=next((event["edge"] for event in reversed(state["events"]) if event["event"]=="retreat_edge"),None)
    advance_cursor(task)
    if (not last_retreat or a!=last_retreat[1] or state["last_edge"] is not None
            or m.envelopes.initial_egress_cell!=a or measured_cell(task)!=a
            or m.snap(*route[-1][:2],math.degrees(route[-1][2]))!=leg["grid_goal"]):
        raise ValueError("원래 임무 예약과 후진 종료 셀이 불일치")
    state["phase"]="braking"
    m.envelopes.initial_egress_cell=None
    leg["mode"]="retreat_prefix"
    leg["retreat_prefix"]=dict(goal_cell=a,full_mission_goal=leg["grid_goal"],pivot_edge=[a,b],
        revision=len(task.core.history),slot=slot,brake_requested_s=task.now,brake_pose=list(task.poses[1]),
        accepted_pivot_command=commands[1])
    record(task,"prefix_brake",edge=[a,b])
    m.holds[1]=task.poses[1]
    task.rigs[1].park(True)
    # A later parking lease must begin at the measured stop. Capture the exact
    # booking above before cancelling its unexecuted suffix for both robots.
    task.core.stop(task.now,"TABLE3_RETREAT_PREFIX_BRAKE")
    return ((0.,0.),(0.,0.))


def finish_braking(task,leg):
    """Confirm the stopped physical base without applying the planned pivot."""
    from local_geometry import DOCK_HEADING_TOLERANCE
    evidence=leg["retreat_prefix"]
    yield from task.delay(.55)
    env=task.m.envelopes
    pose=task.poses[1]
    cell=measured_cell(task)
    goal=tuple(evidence["goal_cell"])
    start=leg["start_pose"]
    distance=(pose[0]-start[0])*math.cos(start[2])+(pose[1]-start[1])*math.sin(start[2])
    stopped=task.stopped(1)
    if (not stopped or cell!=goal or abs(math.remainder(pose[2]-task.m.angle(goal[2]),2*math.pi))>=DOCK_HEADING_TOLERANCE
            or not leg.get("wheel_feedback") or distance<=0 or not env.observed_clear(1,pose,pose)):
        raise ValueError("table3 후진 끝 셀에서 방향·실제 바퀴·정차 확인 실패")
    evidence.update(verified=True,stopped=True,measured_cell=cell,measured_pose=list(pose),end_s=task.now,
                    arm_reverse_distance_m=distance)
    leg["end_s"]=task.now
    task.active_legs.pop(1,None)
    task.table3_departure["phase"]="parked"
    record(task,"prefix_parked")
    task.log(1,"TABLE3_RETREAT_VERIFIED")
