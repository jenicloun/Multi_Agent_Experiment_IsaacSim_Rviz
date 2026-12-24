#!/usr/bin/env bash
# 배포 파일을 오프라인에서 검사하거나, 마지막 물리 실행을 성공본과 비교한다.
set -euo pipefail
source "$(dirname "$0")/environment.sh"
cd "$root"
case "${1:-files}" in
    files)
        if ((shared_image)); then
            echo '이미지에서 복사한 실행 파일과 안내서의 검사값이 일치합니다.'
            exit 0
        fi
        sha256sum --check --quiet verification/installer.sha256
        sha256sum --check --quiet verification/files.sha256
        sha256sum --check --quiet rviz/files.sha256
        echo '설치 파일, 시뮬레이션 모델과 RViz 부품의 검사값이 모두 일치합니다.'
        if command -v python3 >/dev/null; then
            python3 -sB verification/check_package.py
            python3 -sB rviz/parts.py
        fi ;;
    installed)
        if ((shared_image)); then
            echo 'Docker에서 실행한 결과는 bash check.sh result로 확인하세요.' >&2
            exit 2
        fi
        python3 -sB verification/check_package.py --result "$workspace/state/current_state.json" ;;
    result)
        require_agreement
        require_docker
        docker volume inspect robot-packing-state >/dev/null 2>&1 || {
            echo '먼저 bash run.sh physics로 물리 실행을 완료하세요.' >&2
            exit 2
        }
        docker run --rm --network none --pull=never --read-only \
            --security-opt=no-new-privileges --cap-drop ALL --env ACCEPT_EULA \
            --mount type=volume,src=robot-packing-state,dst=/workcell/state,readonly,volume-nocopy \
            --entrypoint /isaac-sim/kit/python/bin/python3 "$image" -sB \
            /workcell/application/verification/check_package.py --result /workcell/state/current_state.json ;;
    *) echo '사용법  bash check.sh [files|installed|result]' >&2; exit 2 ;;
esac
