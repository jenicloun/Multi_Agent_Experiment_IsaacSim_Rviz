#!/usr/bin/env bash
# 호스트에 이미 설치된 6.0.1을 사용하는 경우. Docker 실행은 run.sh를 사용한다.
set -euo pipefail
source "$(dirname "$0")/environment.sh"
prepare_arguments "$@"
check_host
(cd "$root" && sha256sum --check --quiet verification/files.sha256)
if ((show_window)); then check_display; fi
export ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
export SIMULATION_STATE="$workspace/state" SIMULATION_SCRATCH="$workspace/runs"
export SIMULATION_KIT_CACHE="$workspace/kit"
mkdir -p "$SIMULATION_STATE" "$SIMULATION_SCRATCH" "$SIMULATION_KIT_CACHE"
exec bash "$root/start_simulation.sh" "${simulation_arguments[@]}"
