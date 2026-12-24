"""Check connectivity of the static, oriented CBS graph at a measured robot posture."""
from heapq import heappop, heappush
from itertools import count


def reachable_reverse_limit(m, robot, start, component):
    from planner import DIR
    dx,dy=DIR[start[2]]
    reachable=set(map(tuple,component))
    last=start
    while True:
        candidate=(last[0]-dx,last[1]-dy,start[2])
        if candidate not in reachable or not m.envelopes.step(robot,last,candidate):
            return last
        last=candidate


def inspect_start(m, robot, start, goal):
    """Exhaust a disconnected component, or stop at the first static path to goal.

    This is a diagnostic, never a route grant. Excluding peers and sensor hits
    makes a disconnected component a certificate that scheduling cannot fix it.
    """
    env = m.envelopes
    if not env.cell_grid:
        raise ValueError("점유지도 셀 기반의 CBS 격자가 필요합니다")
    start, goal = tuple(start), tuple(goal)
    grid = m.navigation_grid

    def static_edge(source, target):
        x, y = target[:2]
        if not (0 <= x < grid.width and 0 <= y < grid.height):
            return "outside_map"
        if m.occupied_cells[y, x]:
            return "occupied_cell"
        if not env.sweep(robot, source, target, env.cargo[robot]):
            return "static_swept_footprint"
        return "clear"

    # Prefer cells near the goal. A negative result still explores all states.
    order = count()
    initial_cursor=env.initial_egress_cell if robot==1 else None
    queue = [(0, next(order), start, initial_cursor)]
    visited = {(start,initial_cursor)}
    first_edges = []
    while queue:
        _, _, source, cursor = heappop(queue)
        if source == goal:
            break
        for target in env.neighbors(robot, source):
            if target == source:
                continue
            allowed,next_cursor=env.egress_transition(robot,cursor,source,target)
            if not allowed:
                if source==start:
                    first_edges.append(dict(target=target,result="departure_direction"))
                continue
            if (cursor is not None and source in env.initial_egress_rejected
                    and source[:2]==target[:2] and source[2]!=target[2]):
                if source==start: first_edges.append(dict(target=target,result="departure_pivot_feedback"))
                continue
            if (target,next_cursor) in visited: continue
            result = static_edge(source, target)
            if source == start:
                first_edges.append(dict(target=target, result=result))
            if result == "clear":
                visited.add((target,next_cursor))
                distance = abs(goal[0] - target[0]) + abs(goal[1] - target[1])
                heappush(queue, (distance, next(order), target, next_cursor))

    poses={pose for pose,_ in visited}
    reached = goal in poses
    proof = dict(start=start, goal=goal, reachable_goal=reached,
                 reachable_poses=len(poses), exhausted=not reached, first_edges=first_edges,
                 initial_egress_cursor=initial_cursor)
    if not reached:
        proof["component"] = sorted(poses)
    return proof
