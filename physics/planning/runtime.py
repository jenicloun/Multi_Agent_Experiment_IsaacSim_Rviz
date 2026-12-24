"""독립적인 포장 임무 한 번을 준비하고 결과를 검사한다."""
import json
import os
import shutil
import time
from pathlib import Path

from map_release import atomic
from control_clock import SCHEDULE, HZ

ROOT = Path(__file__).resolve().parents[1]
WORKCELL = ROOT / "workcell"
DESTINATIONS = {
    "camera": "box1", "driver": "box1", "little_box": "box1",
    "tape_1": "box2", "tape_2_a": "box2", "tape_2_b": "box2",
    "box1": "table3", "box2": "table3",
}


def state_path():
    return Path(os.environ["SIMULATION_STATE"]) / "current_state.json"


def prepare_run():
    """시뮬레이션 제어는 성공본의 고정 입력만 읽는다."""
    for key in tuple(os.environ):
        if key.startswith(("PACKING_", "TRANSPORT_")):
            del os.environ[key]
    work = Path(os.environ["SIMULATION_WORK"]) / "task"
    work.mkdir(parents=True, exist_ok=False)
    os.environ.update(
        TRANSPORT_RUN=str(work), TRANSPORT_GRASP_MODE="truth",
        PACKING_PROFILE="face-center", PACKING_POLICY="finish-first",
        PACKING_TRIAL="all", PACKING_FAST="1", PACKING_STRAIGHT_CELLS="1",
        PACKING_ADVANCE_DISJOINT="0", PACKING_RETAIN_PEER="1",
        PACKING_REPLAY_PLAN=str(WORKCELL / "approved_routes.json"),
        PACKING_REPLAY_INITIAL=str(WORKCELL / "starting_positions.json"),
        PACKING_PORTABLE_PARENT="verified_workcell",
    )
    shutil.copyfile(WORKCELL / "grid.json", work / "grid.json")
    atomic(state_path(), {"phase": "STARTING", "updated": time.time()})
    return work


def report_failure(error):
    try:
        atomic(state_path(), {"phase": "FAILED", "error": str(error)[:300], "updated": time.time()})
    except OSError:
        pass


def check_task(task):
    def require(condition, description):
        if not condition:
            raise ValueError("완료 검증 실패 · " + description)

    require(task["phase"] == "DONE" and task["packing_complete"] and not task["error"], "작업 종료")
    require(not task["unsafe_contacts"] and not task["active_constraints"], "충돌과 그리퍼 연결 해제")
    require(not task["worker_faults"] and task["actions"] == ["DONE"] * 3, "세 로봇의 작업 종료")
    require(set(task["transported"]) == {"box1", "box2"}, "상자 두 개 운반")
    require(task["assignments"] == {"box1": "husky_panda", "box2": "jackal_piper"}, "운반 담당")
    for name, goal in DESTINATIONS.items():
        obj = task["objects"][name]
        require(obj["location"] == goal and obj["owner"] is None, name + " → " + goal)
    events = {(actor, action): t for t, actor, action in task["events"]}
    for item, goal in DESTINATIONS.items():
        actor = task["assignments"].get(item, "ur5e")
        require((actor, f"RELEASED {item} {goal}") in events, "물체 놓기 " + item)
    for name in ("tape_2_a", "tape_2_b"):
        require(("husky_panda", "RELEASED " + name + " handoff") in events, "Panda 인계 " + name)
    requires_pair = ("RELEASE_BATCH driver camera", "RELEASED driver handoff", "RELEASED camera handoff")
    require(all(("jackal_piper", key) in events for key in requires_pair), "Piper 양팔 인계")
    start, left, right = [events["jackal_piper", key] for key in requires_pair]
    require(start <= min(left, right) and abs(left - right) <= 1 / 60, "Piper 동시 놓기")
    boxes = {}
    for name, actor in task["assignments"].items():
        info = task["handoffs"][name]
        dropped, returned = info["supported_released_at_s"], info["arm_retracted_at_s"]
        require(info["carrier"] == actor and 0 < dropped < returned <= task["time"], "팔 복귀 " + name)
        boxes[name] = dict(carrier=actor, released=dropped, retracted=returned)
    motions = task["timings"]["arm_motion"]
    timing_errors = []
    for name, commands in SCHEDULE["arms"].items():
        actual = [row for row in motions if row["tcp"] == name]
        require(len(actual) == len(commands), name + " 관절 명령 수")
        for row, command in zip(actual, commands):
            require(row["joint_target"] == command["joints"], name + " 관절 목표")
            timing_errors.append(abs(round(row["issued_s"] * HZ) - command["step"]))
    plans = task["plans"]
    bookings = SCHEDULE["reservations"]
    require(len(plans) == len(bookings), "주행 예약 수")
    for plan, booking in zip(plans, bookings):
        require(plan["itinerary"] == booking["itinerary"], "승인된 작업대 방문 순서")
        timing_errors.append(abs(round(plan["epoch"] * HZ) - booking["step"]))
    return dict(paired_release=left, locations=DESTINATIONS, boxes=boxes,
                arm_commands=len(motions), reservations=len(plans),
                maximum_timing_difference_steps=max(timing_errors),
                unsafe_contacts=0, active_grips=0, simulation_seconds=task["time"])


def validate_result(work):
    result = check_task(json.loads((work / "packing.json").read_text()))
    state = json.loads(state_path().read_text())
    if state["phase"] != "VERIFYING":
        raise ValueError("작업의 마지막 동작 상태가 없습니다.")
    state.update(phase="DONE", result=result, updated=time.time(), routes=[[], []])
    atomic(state_path(), state)
    print("완료 검증 통과 · 물체 6개 분류, 양팔 인계, 상자 2개 전달과 팔 복귀", flush=True)
    print(json.dumps(result, ensure_ascii=False), flush=True)
