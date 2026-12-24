"""Stop a navigation-only trial at the second pivot of the original live mission grant."""
import math
import json

from departure_execution import measured_cell
from local_geometry import DOCK_HEADING_TOLERANCE


def sample_reserved_pose(task,tick):
    """Post-physics feedback paired with the grant in force before this tick's control update."""
    leg=task.active_legs.get(1)
    if not leg or not task.table3_departure:
        return
    core=task.core
    rig=task.rigs[1]
    revision=len(core.history) if core.plan else None
    slot=core.slot if core.plan else None
    edge=core.history[-1]["grid_paths"][1][slot:slot+2] if core.plan else None
    cmd=task.last_cmd[1] if core.plan else (0.,0.)
    row=dict(t=task.now,tick=tick,pose=task.poses[1],revision=revision,slot=slot,edge=edge,cmd=cmd,
             wheels={n:float(rig.angles[n]) for n in rig.drives},braking="turn_straight_prefix" in leg)
    with (task.m.run/"turn_straight_trace.jsonl").open("a") as out:
        print(json.dumps(row),file=out)
    if task.table3_departure["phase"]=="closed":
        allowed=([leg["turn_straight_prefix"]["goal_cell"]] if row["braking"] else edge)
        if allowed and measured_cell(task)[:2] not in {tuple(q[:2]) for q in allowed}:
            raise ValueError(f"첫 회전·직선 주행 중 실제 차체가 예약 셀을 벗어남 · 물리 틱 {tick}")


def straight_after_turn(path, slot):
    first = path[slot:slot+2]
    if len(first)!=2 or first[0][:2]!=first[1][:2] or (first[1][2]-first[0][2])%2!=1:
        raise ValueError("table3 출발 뒤 첫 회전 예약 불일치")
    straight = []
    for a,b in zip(path[slot+1:],path[slot+2:]):
        if a==b:
            continue
        if a[:2]==b[:2]:
            if not straight or (b[2]-a[2])%2!=1:
                break
            return first,straight,[a,b]
        delta = b[0]-a[0],b[1]-a[1]
        if (abs(delta[0])+abs(delta[1])!=1 or a[2]!=b[2] or a[2]!=first[1][2]
                or straight and delta!=(straight[0][1][0]-straight[0][0][0],straight[0][1][1]-straight[0][0][1])):
            break
        straight.append([a,b])
    raise ValueError("전체 임무의 첫 회전부터 다음 회전까지 연속 직선 예약 없음")


def brake_at_next_turn(task, commands):
    departure = task.table3_departure
    if not task.core.plan or not departure or departure["phase"]!="closed" or 1 not in task.active_legs:
        return commands
    leg = task.active_legs[1]
    if "turn_straight_prefix" in leg:
        return commands
    proof = leg.get("turn_straight_tracking")
    if proof is None:
        event = next(row for row in departure["events"] if row["event"]=="consumed")
        route = task.core.history[event["revision"]-1]["grid_paths"][1]
        first,straight,next_turn = straight_after_turn(route,event["slot"])
        if first!=event["edge"] or route[-1]!=leg["grid_goal"]:
            raise ValueError("첫 회전과 전체 임무 예약 불일치")
        proof = dict(first_pivot_edge=first, straight_edges=straight, pivot_edge=next_turn,
                     origin_revision=event["revision"], first_slot=event["slot"], full_mission_goal=route[-1],
                     commanded_edges=0, measured_cells=[first[0][:2]])
        leg["turn_straight_tracking"] = proof
    edges = proof["straight_edges"]
    reached = proof["measured_cells"]
    cell = measured_cell(task)
    if cell[:2]!=tuple(reached[-1]):
        k=len(reached)-1
        if k>=len(edges) or cell[:2]!=tuple(edges[k][1][:2]):
            raise ValueError("첫 회전 또는 연속 직선의 실제 셀 이탈")
        reached.append(cell[:2])
    if not any(commands[1]):
        return commands
    current = task.core.history[-1]["grid_paths"][1]
    slot = task.core.slot
    edge = current[slot:slot+2]
    if len(edge)!=2 or current[-1]!=proof["full_mission_goal"]:
        raise ValueError("전체 임무의 승인된 CBS 간선 없음")
    count = proof["commanded_edges"]
    if not count and edge==proof["first_pivot_edge"]:
        return commands
    if commands[1][0] and count<len(edges) and edge==edges[count]:
        if not count:
            desired=task.m.angle(edge[0][2])
            if cell!=tuple(edge[0]) or abs(math.remainder(task.poses[1][2]-desired,2*math.pi))>DOCK_HEADING_TOLERANCE:
                raise ValueError("첫 회전 종료 시 실측 셀·방향 불일치")
            proof.update(turn_finished_s=task.now,turn_finished_pose=list(task.poses[1]))
        proof["commanded_edges"] += 1
        return commands
    if count and edge==edges[count-1]:
        return commands
    if (edge!=proof["pivot_edge"] or commands[1][0] or not commands[1][1] or count!=len(edges)
            or len(reached)!=1+len(edges) or cell!=tuple(edge[0])):
        raise ValueError("첫 회전 뒤 실제 주행이 연속 직선 전체 예약과 불일치")
    proof.update(goal_cell=edge[0], revision=len(task.core.history), slot=slot,
                 brake_requested_s=task.now, brake_pose=list(task.poses[1]), accepted_pivot_command=commands[1])
    leg["mode"]="turn_straight_prefix"
    leg["turn_straight_prefix"]=leg.pop("turn_straight_tracking")
    task.m.holds[1]=task.poses[1]
    task.rigs[1].park(True)
    task.core.stop(task.now,"TABLE3_STRAIGHT_PREFIX_BRAKE")
    return ((0.,0.),(0.,0.))


def confirm_stop(task,leg):
    proof=leg["turn_straight_prefix"]
    yield from task.delay(.55)
    pose=task.poses[1]
    cell=measured_cell(task)
    if (not task.stopped(1) or cell!=tuple(proof["goal_cell"]) or not leg.get("wheel_feedback")
            or abs(math.remainder(pose[2]-task.m.angle(cell[2]),2*math.pi))>=DOCK_HEADING_TOLERANCE
            or not task.m.envelopes.observed_clear(1,pose,pose)):
        raise ValueError("두 번째 회전 전 정차·실측 셀·방위 또는 바퀴 피드백 불일치")
    proof.update(verified=True,stopped=True,measured_pose=list(pose),measured_cell=cell,end_s=task.now)
    leg["end_s"]=task.now
    task.active_legs.pop(1)
    task.log(1,"TABLE3_STRAIGHT_VERIFIED")
