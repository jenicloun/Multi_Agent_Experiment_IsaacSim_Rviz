"""성공한 실행의 60 Hz 명령과 승인 시각을 물리 계산에 연결한다.

관절 목표는 제어기에 입력하고 위치와 접촉은 매 단계 PhysX에서 다시 얻는다.
손가락, 팔의 시작 피드백이 제어 허용 범위를 벗어나면 그 목표를 적용하지 않는다.
"""
import json
from pathlib import Path

SCHEDULE = json.loads((Path(__file__).resolve().parents[1] / "workcell" / "control_schedule.json").read_text())
HZ = SCHEDULE["frequency"]


def motion_commands(scene, commands):
    """다음 관절 목표를 확인한다. 홈 이동이나 강체 위치를 강제로 설정하지 않는다."""
    entries = []
    for arm, target in commands:
        index = sum(row["tcp"] == arm.tcp for row in scene.arm_motion)
        history = SCHEDULE["arms"][arm.tcp]
        if index >= len(history) or history[index]["joints"].keys() != target.keys():
            raise ValueError(f"{arm.tcp} 관절 명령 순서가 달라졌습니다. 명령 {index + 1}")
        entries.append(history[index])
    due = max(entry["step"] for entry in entries)
    if any(entry["step"] != due for entry in entries):
        raise ValueError("양팔 명령의 기준 물리 시각 불일치")
    while round(scene.now * HZ) < due:
        yield
    for (arm, _), entry in zip(commands, entries):
        actual = arm.rig.read()
        for joint, value in entry["start"].items():
            limit = .006 if "finger" in joint or "gripper" in joint else .056
            if abs(actual[joint] - value) > limit:
                raise ValueError(f"{joint} 명령 전 피드백 불일치 · 물리 단계 {due}")
    return [(arm, dict(entry["joints"])) for (arm, _), entry in zip(commands, entries)]


def booking_due(index, now):
    entries = SCHEDULE["reservations"]
    return index >= len(entries) or round(now * HZ) >= entries[index]["step"]
