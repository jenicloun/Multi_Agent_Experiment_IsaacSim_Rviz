"""로봇 팔의 기본 자세와 적재 자세. 이동 예약과 실행기가 같은 값을 사용한다."""

UR_HOME = dict(zip(("shoulder_pan_joint","shoulder_lift_joint","elbow_joint",
                     "wrist_1_joint","wrist_2_joint","wrist_3_joint"),
                    (0., -1.75, 1.90, -1.72, -1.57, 0.)))
# 팔꿈치를 센서 양옆으로 접는다. 물체를 잡은 손가락은 건드리지 않는다.
FOLDED = {2: .73, 3: -.86, 5: 1.19}
# box2는 양손 사이 간격을 유지한 채 베이스 좌표의 상자 바닥 중심으로 잡는다.
BOX_REACH = .36
BOX_HEIGHT = .765

def home_joints(models):
    return [dict(profile["rest"]) for profile in models] + [UR_HOME.copy()]

def folded(arm):
    angles = {1: -.102 if arm.side=="left" else .102, **FOLDED}
    return {**arm.rest, **{f"{arm.side}_joint{k}":q for k,q in angles.items()}}
