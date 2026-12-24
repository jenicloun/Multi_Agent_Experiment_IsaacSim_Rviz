"""Prove separation of measured compound bodies at the two final packing berths."""
import math

import numpy as np
from scipy.optimize import linprog

from forward_drive import DockShift, dock_sample_bound
from local_geometry import DOCK_HEADING_TOLERANCE


def _at_berth(pose, station, distance):
    return (math.dist(pose[:2], station[:2]) <= distance + 1e-8 and
            abs(math.remainder(pose[2] - station[2], 2 * math.pi)) < DOCK_HEADING_TOLERANCE)


def _approach(env, robot, edge, station):
    a, b = edge
    if a == b:
        return _at_berth(b, station, env.m.grid / 4)
    part = env.forward_segment(robot, a, b)
    if isinstance(part, DockShift):
        return b == station
    if part is None or part[0] or abs(part[1]) > env.m.grid + 1e-8:
        return False
    if abs(math.remainder(b[2] - station[2], 2 * math.pi)) > 1e-7:
        return False
    dx, dy = b[0] - station[0], b[1] - station[1]
    return (abs(-dx * math.sin(b[2]) + dy * math.cos(b[2])) < 1e-7 and
            math.dist(a[:2], station[:2]) > math.hypot(dx, dy))


def _swept_parts(polys, poses, margin, heading, sample_error):
    points = np.asarray(poses)
    if heading:
        # Convex hull of the vertex arc endpoints plus its sagitta contains all intermediate yaws.
        points = np.repeat(points, 3, axis=0)
        points[:, 2] += np.tile((-heading, 0., heading), len(poses))
    c, s = np.cos(points[:, 2]), np.sin(points[:, 2])
    rotations = np.stack((c, s, -s, c), axis=1).reshape(-1, 2, 2)
    parts = []
    for local in polys:
        vertices = np.asarray(local)
        xy = vertices[:, :2] @ rotations + points[:, None, :2]
        z = np.broadcast_to(vertices[:, 2], xy.shape[:2])
        cloud = np.column_stack((xy.reshape(-1, 2), z.ravel()))
        radius = np.linalg.norm(vertices[:, :2], axis=1).max()
        pad = margin + radius * (1 - math.cos(heading / 4)) + sample_error(radius)
        lo, hi = cloud.min(axis=0), cloud.max(axis=0)
        lo[:2] -= pad
        hi[:2] += pad
        parts.append((cloud, pad, lo, hi))
    return parts


def _separate(left, right):
    a, pa, lo, hi = left
    b, pb, low, high = right
    if np.any(hi < low - 1e-8) or np.any(high < lo - 1e-8):
        return True
    # Seek a separating plane. Validate the returned normal against every original
    # vertex, including the support function of both world-axis tracking squares.
    centre = (lo + hi + low + high) / 4
    a, b = a - centre, b - centre

    def separated(normal):
        norm = np.linalg.norm(normal)
        if norm < 1e-10:
            return False
        normal = normal / norm
        return (b @ normal).min() - (a @ normal).max() > (pa + pb) * np.abs(normal[:2]).sum() + 1e-7

    if separated(b.mean(axis=0) - a.mean(axis=0)):
        return True
    # Unknowns are the plane normal (3), intercept, clearance and |nx|, |ny|.
    n, m = len(a), len(b)
    inequalities = np.zeros((n + m + 4, 7))
    inequalities[:n, :3] = a
    inequalities[:n, 3] = -1
    inequalities[:n, 5:] = pa
    inequalities[n:n+m, :3] = -b
    inequalities[n:n+m, 3:5] = 1
    inequalities[n:n+m, 5:] = pb
    for k in range(4):
        inequalities[n+m+k, k // 2] = 1 if k % 2 == 0 else -1
        inequalities[n+m+k, 5 + k // 2] = -1
    solution = linprog([0, 0, 0, 0, -1, 0, 0], A_ub=inequalities,
                       b_ub=np.zeros(n + m + 4), bounds=[(-1, 1)] * 3 +
                       [(None, None), (0, None), (0, 1), (0, 1)], method="highs")
    return bool(solution.success and separated(solution.x[:3]))


def _regions(env, i, edge, polys, station, base_pad, line_budget=None):
    a, b = edge
    m = env.m
    stationary = a == b
    # For a future final arrival the drive loop also enforces grid/4. For an
    # already held robot we know its measured centre and heading.
    landing_xy = min(m.grid / 4, m.cfg["goal_tolerance_m"])
    at_goal = _at_berth(b, station, m.grid / 4)
    if stationary:
        held = i in m.holds and tuple(m.holds[i]) == b
        if not held and not at_goal:
            wait=env.forward_segment(i,a,b)
            return [_swept_parts(polys,[b],base_pad+max(m.grid/2,env.forward_padding(i,wait,a,b,env.cargo[i])),
                                 .14,lambda r:0.)]
        return [_swept_parts(polys, [b], base_pad + (0. if held else landing_xy),
                             0. if held else DOCK_HEADING_TOLERANCE, lambda r: 0.)]
    seg = env.forward_segment(i, a, b)
    pad = base_pad + (env.forward_padding(i, seg, a, b, env.cargo[i]) if line_budget is None else line_budget)
    if isinstance(seg, DockShift):
        samples = env.edge_samples(i, a, b)
        count = len(samples) - 1
        def error(radius):
            return dock_sample_bound(a, b, radius, count, seg.base_ahead_m)
        regions = [_swept_parts(polys, samples[j:j+9], pad, 0., error)
                   for j in range(0, count, 8)]
    elif seg[0] and a[:2] == b[:2]:
        samples = env.edge_samples(i, a, b)
        sagitta = 1 - math.cos(abs(seg[0]) / (2 * (len(samples) - 1)))
        regions = [_swept_parts(polys, samples[j:j+9], pad, 0., lambda r: r*sagitta)
                   for j in range(0, len(samples) - 1, 8)]
    else:
        regions = [_swept_parts(polys, edge, pad, 0., lambda r: 0.)]
    if at_goal:
        regions.append(_swept_parts(polys, [b], base_pad + landing_xy,
                                    DOCK_HEADING_TOLERANCE, lambda r: 0.))
    return regions


def handoff_berth(env):
    """The Piper wait lease is tied to its measured, stowed short-face posture."""
    if (len(env.terminal_shapes)!=2 or 1 not in env.m.holds or 1 not in env.parked_regions
            or any(w is not None for w in env.workspace)): return None
    m=env.m
    hold=tuple(m.holds[1])
    if m.snap(*hold[:2],math.degrees(hold[2]))!=m.snap(*m.docks[1]["jackal_direct"]): return None
    region_pose=env.parked_regions[1][0]
    if (math.dist(hold[:2],region_pose[:2])>.01 or
            abs(math.remainder(hold[2]-region_pose[2],2*math.pi))>.035): return None
    station=m.snap(*m.docks[0]["husky_table1"])
    if not env.dock_legs[0] or env.dock_legs[0][1]!=station: return None
    if any(env.terminal_shapes[i][0]!=env.cargo[i] for i in (0,1)): return None
    return m.grid_pose(station),hold


def _handoff_memo(env,hold):
    refs=tuple(env.terminal_shapes[i] for i in (0,1))
    memo=getattr(env,"_handoff_geometry",None)
    if memo is None or memo[1]!=hold or any(old is not cur for old,cur in zip(memo[0],refs)):
        memo=(refs,hold,{},{},{})
        env._handoff_geometry=memo
    return memo


def _handoff_clear(env,edge,station,hold,peer_pad,tracking,budget):
    refs,_,parked,checks,_=_handoff_memo(env,hold)
    pad=peer_pad+tracking/2
    if pad not in parked:
        fixed=_swept_parts(refs[1][1],[hold],pad,0.,lambda r:0.)
        parked[pad]=(fixed,np.array([p[2] for p in fixed]),np.array([p[3] for p in fixed]))
    key=(edge,pad,budget)
    if key not in checks:
        fixed,low,high=parked[pad]
        clear=True
        for group in _regions(env,0,edge,refs[0][1],station,pad,budget):
            for part in group:
                near=np.where(np.all(high>=part[2]-1e-8,axis=1) & np.all(low<=part[3]+1e-8,axis=1))[0]
                if not all(_separate(part,fixed[j]) for j in near):
                    clear=False
                    break
            if not clear: break
        if len(checks)>=1024: checks.clear()
        checks[key]=clear
    return checks[key]


def handoff_tracking(env,i,seg,a,b,original):
    if i or seg[0] or abs(abs(seg[1])-env.m.grid)>1e-7: return original
    berth=handoff_berth(env)
    if berth is None or tuple(b)!=berth[0]: return original
    station,hold=berth
    from footprint import PEER_PADDING_M
    edge=(tuple(a),tuple(b))
    budgets=_handoff_memo(env,hold)[4]
    if edge not in budgets:
        def clear(pad):
            return _handoff_clear(env,edge,station,hold,PEER_PADDING_M,0.,pad)
        lower,upper=min(original,env.m.grid/4),original
        if clear(upper): lower=upper
        elif clear(lower):
            for _ in range(12):
                trial=(lower+upper)/2
                if clear(trial): lower=trial
                else: upper=trial
        budgets[edge]=lower
    return budgets[edge]


def handoff_pair_separated(env,edges,peer_pad,tracking):
    berth=handoff_berth(env)
    if berth is None: return False
    station,hold=berth
    if tuple(edges[1][0])!=hold or tuple(edges[1][1])!=hold: return False
    a,b=(tuple(v) for v in edges[0])
    part=env.forward_segment(0,a,b)
    if part is None: return False
    budget=env.forward_padding(0,part,a,b,env.cargo[0])
    budget=handoff_tracking(env,0,part,a,b,budget)
    return _handoff_clear(env,(a,b),station,hold,peer_pad,tracking,budget)


def final_pair_separated(env, edges, peer_pad, tracking=0.):
    """Return true only with a complete live-shape proof of the entire booked move."""
    if (not env.cell_grid or not env.m.goals or any(w is not None for w in env.workspace)
            or len(env.terminal_shapes) != 2):
        return False
    m = env.m
    edges = tuple((tuple(a), tuple(b)) for a, b in edges)
    stations = tuple((*m.docks[i][name][:2], math.radians(m.docks[i][name][2]))
                     for i, name in enumerate(("husky_final", "jackal_final")))
    limits = []
    sources = []
    for i, (edge, station) in enumerate(zip(edges, stations)):
        if i in m.holds:
            if not _at_berth(m.holds[i], station, m.grid / 4):
                return False
        elif m.goals[i] != m.snap(*station[:2], math.degrees(station[2])):
            return False
        if not _approach(env, i, edge, station):
            return False
        snapshot = env.terminal_shapes.get(i)
        if snapshot is None or snapshot[0] != env.cargo[i] or not len(snapshot[1]):
            return False
        sources.append(snapshot)
        limits.append(tuple(m.holds[i]) if i in m.holds else None)
    memo = getattr(env, "_terminal_separation", None)
    if memo is None or any(old is not source for old, source in zip(memo[0], sources)):
        memo = tuple(sources), {}
        env._terminal_separation = memo
    key = edges, tuple(limits), tracking, peer_pad
    if key not in memo[1]:
        if len(memo[1]) >= 128:
            memo[1].clear()
        regions = [_regions(env, i, edge, src[1], station, peer_pad + tracking / 2)
                   for i, (edge, src, station) in enumerate(zip(edges, sources, stations))]
        memo[1][key] = all(_separate(a, b) for left in regions[0] for right in regions[1]
                           for a in left for b in right)
    return memo[1][key]


def can_measure_final_pair(env, poses):
    if (len(env.terminal_shapes) != 2 or not env.cell_grid or not env.m.goals
            or any(w is not None for w in env.workspace)):
        return False
    m = env.m
    handoff=handoff_berth(env)
    if handoff is not None:
        radius=max(np.linalg.norm(v[:,:2],axis=1).max() for v in env.terminal_shapes[0][1])
        return math.dist(poses[0][:2],handoff[0][:2])<=radius+m.grid
    arrived = []
    for i, name in enumerate(("husky_final", "jackal_final")):
        dock = m.docks[i][name]
        station = (*dock[:2], math.radians(dock[2]))
        if m.goals[i] != m.snap(*dock) or env.terminal_shapes[i][0] != env.cargo[i]:
            return False
        arrived.append(_at_berth(poses[i], station, m.grid/4))
        # Restrict the detailed monitor to the footprint's reach around this actual final berth.
        radius = max(np.linalg.norm(v[:, :2], axis=1).max() for v in env.terminal_shapes[i][1])
        if math.dist(poses[i][:2], station[:2]) > radius + m.grid:
            return False
    return any(arrived)


def measured_pair_separated(env, previous, poses, margin):
    """Use this physics tick's articulated hulls for the actual poses or an entire braking interval."""
    measured = getattr(env, "measured_terminal_pair", None)
    if measured is None or measured[0] != id(env):
        return False
    _, current, refs, solids = measured
    if (any(env.terminal_shapes.get(i) is not refs[i] for i in range(2))
            or any(w is not None for w in env.workspace)):
        return False
    if previous is None and tuple(map(tuple, poses)) != current:
        return False
    edges = list(zip(current if previous is None else previous, poses))
    bodies = []
    for i, (a, b) in enumerate(edges):
        # braking_path() samples constant-twist arcs. Each rigid vertex follows
        # a circle. Bound its arc sagitta using an upper bound on its endpoint chord.
        turn = abs(math.remainder(b[2] - a[2], 2 * math.pi))
        if turn >= math.pi:
            return False
        chord = math.dist(a[:2], b[:2])
        def sagitta(radius):
            return .5 * (chord + 2 * radius * math.sin(turn / 2)) * math.tan(turn / 4)
        bodies.append(_swept_parts(solids[i], [a] if tuple(a) == tuple(b) else [a,b],
                                   margin, 0., sagitta))
    return all(_separate(a,b) for a in bodies[0] for b in bodies[1])
