#!/usr/bin/env bash
# 내려받은 실행 도구는 저장소를 사용하고 소스 배포본은 로컬에서 빌드한다.
set -euo pipefail
source "$(dirname "$0")/environment.sh"
prepare_arguments "$@"
require_agreement
require_docker
check_host
display_options=()
if ((show_window)); then prepare_display; fi
if ! docker image inspect "$image" >/dev/null 2>&1; then
    if ((shared_image)); then
        pull_shared_image
    else
        bash "$root/install.sh"
    fi
fi
docker run --rm --init --name robot-packing-workcell \
    --pull=never --network none --gpus all --shm-size=1g \
    --security-opt=no-new-privileges --cap-drop ALL \
    --env ACCEPT_EULA --env NVIDIA_DRIVER_CAPABILITIES=all \
    --mount type=volume,src=robot-packing-state,dst=/workcell/state \
    "${display_options[@]}" "$image" "${simulation_arguments[@]}"
