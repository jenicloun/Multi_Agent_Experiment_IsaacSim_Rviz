def agent_state(task, control, travelling, fault, thinking):
    if task.startswith("GRID_ROUTE_UNREACHABLE"):
        return "PLAN_BLOCKED", "고정 시작 자세에서 임무 도크까지 회전 공간 부족"
    if fault:
        category=("FOLLOWER_STALLED" if any(code in fault for code in ("TRACK_","RESERVATION","BRAKING_PATH","TURN_TUBE","FORWARD_EDGE","DRIVE_STALLED","OFF_GRID")) else
                  "PLAN_FAILED" if "NO_STATIC" in fault or "NO_ROUTE" in fault or "IK" in fault else "ARM_EXECUTION_FAILED")
        return category,{"FOLLOWER_STALLED":"주행 추종 실패","PLAN_FAILED":"계획 실패","ARM_EXECUTION_FAILED":"팔·그리퍼 실행 실패"}[category]
    if task == "TABLE3_RETREAT_VERIFIED":
        return "DONE", "table3 출발 후진 완료 · 첫 회전 전 제동·정차 확인"
    if task == "TABLE3_STRAIGHT_VERIFIED":
        return "DONE", "첫 회전·직선 주행 완료 · 다음 회전 전 정차 확인"
    if travelling and control == "TABLE3_STRAIGHT_PREFIX_BRAKE":
        return "BRAKING", "첫 직선 종료 셀에서 제동 중"
    if travelling and control == "TABLE3_RETREAT_PREFIX_BRAKE":
        return "BRAKING", "table3 후진 종료 셀에서 제동 중"
    if not travelling and task.startswith("GRID_STEP "):
        return "DONE", "한 셀 주행 완료 · 정차 확인"
    if task == "DONE": return "DONE", "담당 작업 완료"
    if task.startswith("WAIT_BOX_READY"): return "WAIT_BOX_READY", "담당 박스 준비 대기"
    if task.startswith("WAIT table1"): return "WAIT_OBJECT", "table1 물체 도착·그리퍼 해제 대기"
    if task.startswith("WAIT_STACK"): return "WAIT_STACK", "상자 받침 물체 대기"
    if task.startswith("WAIT_HANDOFF_SLOT"): return "WAIT_SLOT","인계 슬롯 대기"
    if task.startswith("WAIT"): return "WAIT_WORKSPACE", "겹치는 조작 공간 해제 대기"
    if thinking: return "COMPUTING_IK", "팔 접근 자세 계산 중"
    if travelling:
        if control in ("OBSERVED_BLOCKAGE","BRAKING_PATH_BLOCKED","SEPARATION_STOP"):
            return "OBSTACLE_STOP","관측 장애물·제동 외곽 확인"
        if control in ("STALE_SCAN_OR_TF","CLOCK_RESET","MISSED_RESERVATION"):
            return "STALE_STATE","관측 시각·예약 갱신 확인"
        if control in ("PLANNING","TASK_RESERVATION_CHANGED","STARTING"):
            return "COMPUTING_CBS", "공동 이동 경로 계산 중"
        if control in ("WAITING_FOR_WORKSPACE","WAITING_RESERVED","WAITING"):
            return "WAIT_RESERVATION", "예약 구간 개방 대기"
        if control in ("DRIVE_STALLED","TRACK_DEVIATION","MISSED_RESERVATION"):
            return "FOLLOWER_STALLED", "주행 추종 정체"
        if control in ("NO_ROUTE_WITHIN_HORIZON","SEARCH_LIMIT","BRAKING_PATH_BLOCKED","BLOCKED_REJOIN","BLOCKED_SHUTTLE_REJOIN","INTERRUPTED_DOCK_SWEEP_BLOCKED","OFF_GRID_REJOIN_BLOCKED") or control.startswith("SEARCH_LIMIT"):
            return "PLAN_BLOCKED", "충돌 없는 주행 구간 확보 대기"
        return "RUNNING", "도크로 이동 중"
    if task == "READY": return "READY", "시작 대기"
    if task.startswith(("RELEASED","LOWER","PREPLACE")): return "RUNNING", "물체 내려놓기·팔 후퇴 중"
    return "RUNNING", "팔 작업 중"
