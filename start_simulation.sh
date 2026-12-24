#!/usr/bin/env bash
# 한 실행의 임시 파일과 현재 상태를 분리한다. 외부 ROS 환경을 로드하지 않는다.
set -eo pipefail
root="$(cd "$(dirname "$0")" && pwd -P)"
kit="${ISAAC_SIM_ROOT:-/isaac-sim}"
if [[ "${WORKCELL_CONTAINER:-0}" == 1 && "${ACCEPT_EULA:-N}" != Y ]]; then
    echo 'NVIDIA Isaac Sim 이용 약관을 읽고 동의한 경우에만 ACCEPT_EULA=Y를 지정하세요.' >&2
    exit 2
fi
if [[ ! -x "$kit/python.sh" ]] || ! grep -q '^6\.0\.1\([-+]\|$\)' "$kit/VERSION"; then
    echo 'Isaac Sim 6.0.1 및 python.sh가 필요합니다.' >&2
    exit 2
fi
mode="${1:-playback}"
case "$mode" in
    playback) program="$root/playback/replay.py" ;;
    physics) program="$root/physics/planning/simulation.py" ;;
    *) echo '실행 모드는 playback 또는 physics입니다.' >&2; exit 2 ;;
esac
shift || true
export PLAYBACK_SPEED=1 SIMULATION_HEADLESS=0 EXIT_WHEN_FINISHED=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --headless) export SIMULATION_HEADLESS=1 EXIT_WHEN_FINISHED=1 ;;
        --exit-when-finished) export EXIT_WHEN_FINISHED=1 ;;
        --speed)
            if [[ "$mode" != playback || ! "${2:-}" =~ ^(0\.5|1|2|4|8)$ ]]; then
                echo '재생 모드에서만 --speed 0.5, 1, 2, 4, 8을 지정할 수 있습니다.' >&2
                exit 2
            fi
            export PLAYBACK_SPEED="$2"
            shift ;;
        *) echo "알 수 없는 옵션 $1" >&2; exit 2 ;;
    esac
    shift
done
if [[ "$SIMULATION_HEADLESS" != 1 && -z "${DISPLAY:-}" ]]; then
    echo '데스크톱에서 실행하세요. 창 없이 검사하려면 --headless를 사용하세요.' >&2
    exit 2
fi
export SIMULATION_STATE="${SIMULATION_STATE:-/state}"
mkdir -p "$SIMULATION_STATE"
if [[ ! -w "$SIMULATION_STATE" ]]; then
    echo '현재 상태를 저장할 폴더에 쓰기 권한이 없습니다.' >&2
    exit 2
fi
parent="${SIMULATION_SCRATCH:-/tmp}"
mkdir -p "$parent"
SIMULATION_WORK="$(mktemp -d "$parent/workcell.XXXXXXXX")"
export SIMULATION_WORK
export HOME="$SIMULATION_WORK/home" TMPDIR="$SIMULATION_WORK/temporary"
export XDG_CACHE_HOME="$HOME/.cache" XDG_CONFIG_HOME="$HOME/.config" XDG_DATA_HOME="$HOME/.local/share"
export CUDA_CACHE_PATH="$XDG_CACHE_HOME/cuda" __GL_SHADER_DISK_CACHE_PATH="$XDG_CACHE_HOME/shaders"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 PYTHONUNBUFFERED=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_DISTRO ROS_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV CONDA_PREFIX
mkdir -p "$HOME" "$TMPDIR" "$CUDA_CACHE_PATH" "$__GL_SHADER_DISK_CACHE_PATH" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME"
cd "$SIMULATION_WORK"
echo "Isaac Sim 6.0.1 · $mode · 작업 폴더 $SIMULATION_WORK"
# 실행 중 확장 모듈을 교체하지 않는다. 리눅스 파일 변경 감시 자원을 점유하지 않게 한다.
exec "$kit/python.sh" "$program" --portable-root "${SIMULATION_KIT_CACHE:-$SIMULATION_WORK/kit}" \
    --/app/extensions/fsWatcherEnabled=false \
    --/app/extensions/registryEnabled=false --/app/enableStdoutOutput=true --/log/level=error
