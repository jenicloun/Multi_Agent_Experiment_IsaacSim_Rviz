#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/environment.sh"
installed=0
if [[ "${1:-}" == --installed ]]; then
    installed=1
    shift
fi
usage='사용법  bash run_rviz.sh [--installed] [playback|live] [--speed 2] [--exit-when-finished]'
if ((shared_image)); then
    usage='사용법  bash run_rviz.sh [playback|live] [--speed 2] [--exit-when-finished]'
fi
mode=playback
case "${1:-}" in
    playback|live) mode="$1"; shift ;;
esac
options=("$mode" "$@")
while [[ $# -gt 0 ]]; do
    case "$1" in
        --exit-when-finished) ;;
        --speed)
            if [[ "$mode" != playback || ! "${2:-}" =~ ^(0\.5|1|2|4|8)$ ]]; then
                echo '배속은 playback에서만 0.5, 1, 2, 4, 8 중에 선택하세요.' >&2
                exit 2
            fi
            shift ;;
        --help|-h) echo "$usage"; exit 0 ;;
        *) echo "$usage" >&2; exit 2 ;;
    esac
    shift
done
if ((shared_image)); then
    if ((installed)); then
        echo '이미지에서 복사한 실행 도구는 Docker를 사용합니다. --installed 옵션을 빼세요.' >&2
        exit 2
    fi
else
    (cd "$root" && sha256sum --check --quiet rviz/files.sha256)
fi
if ((installed)); then
    check_display
    export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
    export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
    export SIMULATION_STATE="$workspace/state" SIMULATION_SCRATCH="$workspace/runs"
    exec bash "$root/rviz/start_rviz.sh" "${options[@]}"
fi
image="$rviz_image"
require_docker
volumes=()
if [[ "$mode" == live ]]; then
    docker volume inspect robot-packing-state >/dev/null 2>&1 || {
        echo '먼저 bash run.sh physics를 실행하세요.' >&2
        exit 2
    }
    volumes+=(--mount type=volume,src=robot-packing-state,dst=/workcell/state,readonly,volume-nocopy)
fi
prepare_display
if ! docker image inspect "$image" >/dev/null 2>&1; then
    if ((shared_image)); then
        pull_shared_image
    else
        docker build --network=none --tag "$image" --file "$root/rviz/Dockerfile" "$root"
    fi
fi
docker run --rm --init --name robot-packing-display --pull=never --network none --shm-size=512m \
    --security-opt=no-new-privileges --cap-drop ALL "${display_options[@]}" "${volumes[@]}" "$image" "${options[@]}"
