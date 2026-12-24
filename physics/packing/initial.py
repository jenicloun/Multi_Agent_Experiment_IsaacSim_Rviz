"""Compare settled simulation feedback before replaying an archived full task."""
import math


def check(actual, expected):
    for key in ("version", "frame", "owners", "locations", "time"):
        if actual[key] != expected[key]:
            raise ValueError("초기 상태 불일치 " + key)
    if actual["robots"].keys() != expected["robots"].keys() or actual["object_poses"].keys() != expected["object_poses"].keys():
        raise ValueError("초기 로봇·물체 ID 불일치")
    for name, rig in actual["robots"].items():
        reference = expected["robots"][name]
        if (not rig["stopped"] or rig["dock"] != reference["dock"]
                or rig["commanded"] != reference["commanded"] or rig["grid"] != reference["grid"]
                or math.dist(rig["measured_xyz"], reference["measured_xyz"]) > .01
                or abs(math.remainder(rig["yaw_deg"] - reference["yaw_deg"], 360)) > 1.5
                or rig["joints"].keys() != reference["joints"].keys()
                or any(abs(q - reference["joints"][j]) > .025 for j,q in rig["joints"].items() if "wheel" not in j)):
            raise ValueError("초기 도크·관절 피드백 불일치 " + name)
    for name, a in actual["object_poses"].items():
        b = expected["object_poses"][name]
        trace = sum(a[i][j]*b[i][j] for i in range(3) for j in range(3))
        angle = math.acos(max(-1., min(1., (trace-1)/2)))
        if angle > .025 or math.dist([a[k][3] for k in range(3)], [b[k][3] for k in range(3)]) > .002:
            raise ValueError("초기 물체 자세 불일치 " + name)
    if (math.dist(actual["ur_mount"]["measured_xyz"], expected["ur_mount"]["measured_xyz"]) > .002
            or any(abs(q-expected["ur_joints"][j]) > .025 for j,q in actual["ur_joints"].items())):
        raise ValueError("초기 UR5e 설치·관절 피드백 불일치")
