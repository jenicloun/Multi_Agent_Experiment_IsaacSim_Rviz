"""Python 표준 도구만으로 실행 전 자료와 제어 명령의 연결을 검사한다."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
CELL = ROOT / "physics" / "workcell"
sys.path.insert(0, str(ROOT / "playback"))
from motion import Motion


def require(test, description):
    if not test:
        raise ValueError(description)


def read(file):
    return json.loads(file.read_text(encoding="utf-8"))


def digest(file):
    checksum = hashlib.sha256()
    with file.open("rb") as source:
        for piece in iter(lambda: source.read(1 << 20), b""):
            checksum.update(piece)
    return checksum.hexdigest()


def validate_files():
    expected = {}
    for line in (ROOT / "verification" / "files.sha256").read_text().splitlines():
        signature, filename = line.split("  ", 1)
        file = ROOT / filename
        require(file.resolve() == file and ROOT in file.parents and file.is_file(), "파일 경로 오류 · " + filename)
        require(filename not in expected and digest(file) == signature, "파일 변형 또는 중복 · " + filename)
        expected[filename] = signature
        if file.suffix == ".py":
            compile(file.read_bytes(), filename, "exec")
    required = {"start_simulation.sh", "desktop.py", "physics/planning/simulation.py", "playback/replay.py",
                "physics/workcell/control_schedule.json", "playback/robot_motion.bin", "playback/workcell_scene.usdc"}
    require(required.issubset(expected), "필수 실행 파일이 검증 목록에 없습니다.")
    for folder in ("physics", "playback", "licenses"):
        for file in (ROOT / folder).rglob("*"):
            if file.is_file() and "__pycache__" not in file.parts:
                name = file.relative_to(ROOT).as_posix()
                require(name in expected, "확인되지 않은 실행 자료 · " + name)
    return len(expected)


def validate_workcell(motion):
    reference = read(ROOT / "verification" / "reference.json")
    scene = read(CELL / "map.json")
    require(reference["map"] == scene["version"], "지도 버전 불일치")
    for name, signature in scene["files"].items():
        require(digest(CELL / name) == signature, "지도 또는 경계 자료 변형 · " + name)
    for file in [ROOT / "playback" / "workcell_scene.usdc", *(ROOT / "physics/models").glob("*/*.usdc")]:
        with file.open("rb") as source:
            require(source.read(8) == b"PXR-USDC", "USD 형상 파일 손상 · " + file.name)
    home = read(CELL / "starting_positions.json")
    require(home["frame"] == "map" and home["version"] == reference["map"], "초기 자세 좌표계 불일치")
    require([p.split("/")[-1] for p in motion.paths[:8]] == motion.names, "물체 이름과 순서 불일치")
    for name, pose in zip(motion.names, motion.poses(0)):
        expected = [row[3] for row in home["object_poses"][name][:3]]
        require(math.dist(expected, pose[:3]) <= .002, "초기 위치 불일치 · " + name)
    routes = read(CELL / "approved_routes.json")
    legs = lambda rows: [(row["robot"], row["dock"]) for row in rows]
    require(legs(routes["legs"]) == legs(reference["legs"]), "도킹 순서 불일치")
    grants = {p["epoch"]: p for p in routes["plans"]}
    for leg in routes["legs"]:
        i = ("husky_panda", "jackal_piper").index(leg["robot"])
        plan = grants[leg["first_command"]["epoch"]]
        require(plan["itinerary"][i] == [leg["dock"]], "저장 경로의 작업대 불일치")
        blocks = plan["blocks"][i]
        require(blocks and all(b["poses"] and "reference_edge" in b for b in blocks), "주행 구간 누락")
        require([b["stop"] for b in blocks if b["stop"]] == [leg["dock"]], "도착점 누락")
    schedule = read(CELL / "control_schedule.json")
    require(schedule["frequency"] == motion.timeline["physicsHz"] == 60, "물리 주기 불일치")
    count = 0
    for name, rows in schedule["arms"].items():
        steps = [row["step"] for row in rows]
        require(steps == sorted(steps) and steps[0] > 0, "명령 순서 오류 · " + name)
        for row in rows:
            require(row["joints"].keys() == row["start"].keys() and
                    all(math.isfinite(value) for key in ("joints", "start") for value in row[key].values()),
                    "관절 값 불일치 · " + name)
        count += len(rows)
    require(count == 268 and len(schedule["reservations"]) == 7, "관절 명령 또는 주행 예약 누락")
    require(len(motion.times) == reference["motion"]["samples"] == 9961 and
            motion.duration == reference["motion"]["duration"] and len(motion.paths) == 57, "동작 시간표 오류")
    require(digest(ROOT / "playback" / "robot_motion.bin") == reference["motion"]["sha256"], "기준 동작 변형")
    require(motion.timeline["verified"] == reference["check"], "완료 결과와 시간표 불일치")
    for key in ("activities", "predictions"):
        sequence = [entry[0] for entry in motion.timeline[key]]
        require(sequence[0] == 0 and sequence[-1] < len(motion.times) and sequence == sorted(set(sequence)),
                "상태 변경 또는 예측 경로 순서 오류")
    motion.check()


def validate_output(file, motion):
    require(file.is_file(), "결과가 없습니다. 먼저 physics 모드를 실행하세요.")
    status = read(file)
    require(status["phase"] == "DONE", f"물리 실행 상태 · {status['phase']} · {status.get('error', '')}")
    outcome = status["result"]
    expected = motion.timeline["verified"]
    hz = motion.timeline["physicsHz"]
    require(status["locations"] == outcome["locations"] == expected["locations"],
            "최종 분류가 다릅니다.")
    require(status["actions"] == ["DONE"] * 3 and set(status["owners"]) == set(expected["locations"])
            and all(v is None for v in status["owners"].values()), "작업 종료 또는 물체 해제 누락")
    require(outcome["arm_commands"] == 268 and outcome["reservations"] == 7 and
            not outcome["unsafe_contacts"] and not outcome["active_grips"], "명령 수, 접촉 또는 그리퍼 상태 오류")
    require(outcome["maximum_timing_difference_steps"] == 0, "성공본과 명령 시각이 다릅니다.")
    require(round(hz * outcome["paired_release"]) == round(hz * expected["paired_release"]),
            "Piper 동시 인계 시각이 다릅니다.")
    require(len(status["poses"]) == 57 and set(outcome["boxes"]) == {"box1", "box2"}, "최종 자세 누락")
    for name, box in outcome["boxes"].items():
        target = expected["boxes"][name]
        require(box["carrier"] == target["carrier"] and all(
            round(hz * box[field]) == round(hz * target[field]) for field in ("released", "retracted")),
            "운반 로봇 또는 상자 놓기와 팔 복귀 시각 불일치 · " + name)
        require(0 < box["released"] < box["retracted"] <= outcome["simulation_seconds"],
                "상자 인계와 팔 복귀 순서 오류 · " + name)
    time = status["seconds"]
    index = round((time - motion.simulation_time(0)) * motion.timeline["fps"])
    require(0 <= index < len(motion.times) and math.isclose(time, motion.simulation_time(index))
            and math.isclose(time, outcome["simulation_seconds"]), "최종 비교 시각 불일치")
    distances, angles = [], []
    for current, goal in zip(status["poses"], motion.poses(index)):
        require(len(current) == 7 and all(map(math.isfinite, current))
                and abs(math.hypot(*current[3:]) - 1) < .0002, "위치 또는 회전 값 오류")
        distances.append(math.dist(current[:3], goal[:3]))
        # 같은 회전의 양수와 음수 표현을 모두 허용한다.
        a, b = current[3:], goal[3:]
        a, b = (tuple(x / math.hypot(*q) for x in q) for q in (a, b))
        separation = min(math.dist(a, b), math.dist(a, [-v for v in b]))
        angles.append(math.degrees(4 * math.asin(min(1., separation / 2))))
    print(f"성공본 대비 최종 자세 최대 차이 · 위치 {max(distances)*1000:.5f} mm · 회전 {max(angles):.5f}도")
    print("실행 결과 확인 · 양팔 동시 해제", outcome["paired_release"], "초 · 최대 명령 시각 차이",
          outcome["maximum_timing_difference_steps"], "단계")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, help="검사할 물리 실행의 current_state.json")
    args = parser.parse_args()
    count = validate_files()
    motion = Motion()
    try:
        validate_workcell(motion)
        print(f"자료 확인 완료 · 파일 {count}개 · 강체 {len(motion.paths)}개 · {len(motion.times):,}개 시점")
        print("지도와 시작 자세, 주행 6구간, 관절 명령 268개, 주행 예약 7회, 최종 분류 일치")
        if args.result:
            validate_output(args.result, motion)
    finally:
        motion.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
        sys.exit(f"검사 중단 · {error}")
