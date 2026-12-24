"""기존 접근 경로의 유효성과 현재 위치의 일치 여부를 확인한다."""
import json
from pathlib import Path
from map_release import atomic
from planner import first_conflict, reserve_grid_paths


def validated(m,starts):
    if getattr(m.envelopes,"cell_grid",False):
        return None
    candidate=m.run/"initial_approach.json"
    if m.holds or not candidate.exists(): return None
    try:
        # Each stored path describes one chassis. Its geometry can remain useful
        # when only the other client requests a different dock. Recombine valid
        # suffixes and certify the complete pair with the current cargo and holds.
        from itertools import product
        rows=[[],[]]
        for saved in json.loads(candidate.read_text()):
            if len(saved)==2:
                for i,path in enumerate(saved): rows[i].append(path)
        choices=[[],[]]
        for i,goal in enumerate(m.goals):
            key=str(i)+"_"+"_".join(map(str,goal))
            if hasattr(m,"route_store"):
                previous=m.route_store/(key+".json")
                if previous.is_file(): rows[i].extend(json.loads(previous.read_text()))
            for row in rows[i]:
                route=[tuple(cell) for cell in row]
                if not route or route[-1]!=goal or starts[i] not in route:
                    continue
                route=route[route.index(starts[i]):]
                if (route not in choices[i] and len(route)-1<=m.cfg["horizon"] and
                        all(valid_edge(m,i,a,b) for a,b in zip(route,route[1:]))):
                    choices[i].append(route)
        for pair in product(*choices):
            if first_conflict(m,pair) is None:
                return list(pair)
        # Keep both spatial routes when changing only timing solves the
        # conflict. The lease includes each final position after arrival.
        for pair in product(*choices):
            timed=reserve_grid_paths(m,pair)
            if timed and first_conflict(m,timed) is None:
                return timed
        return None
    except (ValueError,OSError,IndexError,TypeError):
        return None


def replay_candidate(m,starts):
    """Select an archived joint CBS plan only when live starts, goals and sweeps agree."""
    import os
    filename=os.getenv("PACKING_REPLAY_PLAN")
    if not filename:return None
    if getattr(m.envelopes,"cell_grid",False):
        # Only an explicit archived-physics replay may seed this grid; normal trials always replan.
        source=Path(filename)
        if not os.getenv("PACKING_PORTABLE_PARENT") or not (source.parent/"grid.json").is_file():
            return None
        if json.loads((m.run/"grid.json").read_text())!=json.loads((source.parent/"grid.json").read_text()):
            return None
    if not hasattr(m,"saved_decisions"):
        m.saved_decisions=json.loads(Path(filename).read_text())["plans"]
    for index,decision in enumerate(m.saved_decisions):
        paths=[[tuple(p) for p in path] for path in decision.get("grid_paths",[])]
        if len(paths)!=2 or any(not path or path[0]!=starts[i] or path[-1]!=m.goals[i]
                                or len(path)>m.cfg["horizon"]+1 for i,path in enumerate(paths)):continue
        if any((i in m.holds and any(s!=starts[i] for s in path)) or
               any(not valid_edge(m,i,a,b) for a,b in zip(path,path[1:]))
               for i,path in enumerate(paths)):continue
        if first_conflict(m,paths) is None:
            return index,paths
    return None


def prepared_suffix(m,i,start):
    if getattr(m.envelopes,"cell_grid",False):
        return None
    # An occupied final dock does not invalidate an independent approach.
    # Return only current, checked spatial edges for the joint prefix scheduler.
    source=m.run/"initial_approach.json"
    if not source.exists():return None
    for pair in json.loads(source.read_text()):
        route=[tuple(cell) for cell in pair[i]]
        if not route or route[-1]!=m.goals[i] or start not in route:continue
        route=route[route.index(start):]
        if len(route)<=m.cfg["horizon"]+1 and all(valid_edge(m,i,a,b) for a,b in zip(route,route[1:])):
            return route
    return None


def recent_routes(m,starts,save=None):
    """Revalidate previously accepted CBS paths against this run's measured cargo and reservations."""
    if getattr(m.envelopes,"cell_grid",False):
        return None
    if not hasattr(m,"route_store"):
        m.route_store=m.run/"approach_history"
        m.route_store.mkdir(parents=True,exist_ok=True)
    options=[]
    for i,(start,goal) in enumerate(zip(starts,m.goals)):
        if i in m.holds:
            options.append([[start]])
            continue
        file=m.route_store/(f"{i}_"+"_".join(map(str,goal))+".json")
        try: history=json.loads(file.read_text()) if file.is_file() else []
        except (OSError,ValueError): history=[]
        if save is not None:
            route=[list(q) for q in save[i]]
            if route[-1]==list(goal) and len(route)>1 and route not in history:
                atomic(file,[route,*history[:3]])
            continue
        if not hasattr(m,"carton_hints"):
            import yaml
            m.carton_hints=yaml.safe_load(Path(__file__).with_name("approach_hints.yaml").read_text())
        matching=[]
        prepared=m.run/"initial_approach.json"
        source=json.loads(prepared.read_text()) if prepared.is_file() else []
        for row in [*history,*(pair[i] for pair in source),*([] if m.envelopes.forward else m.carton_hints.get(file.stem,[]))]:
            path=[tuple(q) for q in row]
            if start not in path or path[-1]!=goal: continue
            path=path[path.index(start):]
            if len(path)-1<=m.cfg["horizon"] and all(valid_edge(m,i,a,b) for a,b in zip(path,path[1:])):
                matching.append(path)
        if not matching: return None
        options.append(matching)
    if save is None:
        for h in options[0]:
            for j in options[1]:
                if not first_conflict(m,[h,j]): return [h,j]
    return None


def valid_edge(m,i,a,b):
    return m.packing_step(i,a,b) and m.clear_for(i,m.xy(a),m.xy(b))
