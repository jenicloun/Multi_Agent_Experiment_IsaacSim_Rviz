#!/usr/bin/env bash
# 공통 실행 위치와 Docker 이미지 이름. 기존 ROS 설치나 실행 기록을 읽지 않는다.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
repository=robot-packing
shared_image=0
if [[ -f "$root/launcher.sha256" ]]; then
    shared_image=1
    (cd "$root" && sha256sum --check --quiet launcher.sha256)
    # 실행 파일과 함께 저장한 공개 저장소 이름은 일반 문자열로만 읽는다.
    if [[ -f "$root/repository.txt" ]]; then
        repository="$(<"$root/repository.txt")"
        if [[ ! "$repository" =~ ^[a-z0-9][a-z0-9._-]*/[a-z0-9][a-z0-9._-]*$ ]]; then
            echo 'repository.txt에 Docker Hub의 계정명/저장소명만 한 줄로 적어 주세요.' >&2
            exit 2
        fi
    fi
fi
image="${WORKCELL_IMAGE:-$repository:isaac-sim-6.0.1}"
rviz_image="${RVIZ_IMAGE:-$repository:rviz-jazzy}"
if [[ -e "$root/../.runtime/COLCON_IGNORE" ]]; then
    workspace="$(cd "$root/../.runtime" && pwd -P)/robot_packing"
else
    workspace="$root/.runtime"
fi

simulation_usage() {
    echo '사용법  bash run.sh [playback|physics] [옵션]'
    if ((!shared_image)); then echo '설치한 Isaac Sim을 쓸 때는 run_installed.sh를 사용하세요.'; fi
    echo '  playback       성공 동작을 3차원으로 재생합니다. 기본 모드입니다.'
    echo '  physics        물리 엔진에서 주행과 조작을 다시 계산합니다.'
    echo '  --speed        재생 속도를 0.5, 1, 2, 4, 8 중에서 선택합니다.'
    echo '  --headless     화면 없이 실행합니다. GPU가 필요합니다.'
    echo '  --exit-when-finished     끝까지 실행한 뒤 창을 닫습니다.'
    echo 'Docker에서 실행할 때는 NVIDIA 약관에 동의한 경우에만 앞에 ACCEPT_EULA=Y를 붙이세요.'
}

# 잘못된 명령 때문에 큰 이미지를 받거나 그래픽 연결을 만들지 않도록 먼저 검사한다.
prepare_arguments() {
    local mode=playback
    show_window=1
    case "${1:-}" in
        --help|-h) simulation_usage; exit 0 ;;
        playback|physics) mode="$1"; shift ;;
    esac
    simulation_arguments=("$mode" "$@")
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --headless) show_window=0 ;;
            --exit-when-finished) ;;
            --speed)
                if [[ "$mode" != playback || ! "${2:-}" =~ ^(0\.5|1|2|4|8)$ ]]; then
                    echo '배속은 playback에서만 0.5, 1, 2, 4, 8 중에 선택하세요.' >&2
                    return 2
                fi
                shift ;;
            --help|-h) simulation_usage; exit 0 ;;
            *) echo "알 수 없는 인수 $1" >&2; simulation_usage >&2; return 2 ;;
        esac
        shift
    done
}

require_docker() {
    command -v docker >/dev/null || { echo 'Docker Engine을 먼저 설치하세요.' >&2; return 1; }
    docker info --format '{{.OSType}}' >/dev/null || {
        echo 'Docker 서비스 상태와 현재 계정의 Docker 접근 권한을 확인하세요.' >&2
        return 1
    }
}

pull_shared_image() {
    if [[ ! -f "$root/repository.txt" ]]; then
        echo '실행 폴더의 repository.txt에 Docker Hub의 계정명/저장소명을 저장하세요.' >&2
        return 2
    fi
    docker pull "$image"
}

require_agreement() {
    if [[ "${ACCEPT_EULA:-N}" != Y ]]; then
        echo 'NVIDIA Isaac Sim 약관을 읽고 동의한 경우에만 ACCEPT_EULA=Y를 명령 앞에 붙이세요.' >&2
        echo 'https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html' >&2
        return 2
    fi
}

check_host() {
    if [[ "$(uname -s)" != Linux || "$(uname -m)" != x86_64 ]]; then
        echo '이 패키지의 대상은 Linux x86_64입니다.' >&2
        return 2
    fi
    if [[ ! -e /dev/nvidiactl ]]; then
        echo 'NVIDIA 장치를 찾지 못했습니다. GPU와 드라이버를 먼저 확인하세요.' >&2
        return 2
    fi
}

check_display() {
    if [[ ! "${DISPLAY:-}" =~ ^(unix)?:[0-9]+(\.[0-9]+)?$ ]]; then
        echo '로컬 Linux 그래픽 세션에서 실행하세요. 화면 없이 검사하려면 --headless를 사용하세요.' >&2
        return 2
    fi
    local display_number="${DISPLAY##*:}"
    if [[ ! -S "/tmp/.X11-unix/X${display_number%%.*}" ]]; then
        echo '이 화면의 X11 소켓이 없습니다. X11 또는 XWayland 연결을 확인하세요.' >&2
        return 2
    fi
}

prepare_display() {
    check_display
    command -v xauth >/dev/null || { echo '호스트에 xauth가 필요합니다.' >&2; return 2; }
    mkdir -p "$workspace"
    authorization="$(mktemp -d "$workspace/display.XXXXXXXX")"
    trap 'unlink "$authorization/connection" 2>/dev/null || true; rmdir "$authorization" 2>/dev/null || true' EXIT
    local source="${XAUTHORITY:-$HOME/.Xauthority}"
    if [[ ! -r "$source" ]]; then
        echo '현재 세션의 XAUTHORITY 파일을 읽을 수 없습니다.' >&2
        return 2
    fi
    # 루트 권한이나 전체 X 서버 접근 허용 없이 현재 화면의 쿠키만 제공한다.
    (umask 077; : > "$authorization/connection")
    xauth -i -f "$source" nlist "$DISPLAY" | sed 's/^..../ffff/' |
        xauth -f "$authorization/connection" nmerge -
    if [[ ! -s "$authorization/connection" ]]; then
        echo '현재 디스플레이의 X11 인증 정보를 확인하세요.' >&2
        return 2
    fi
    chmod 0444 "$authorization/connection"
    display_options=(-e "DISPLAY=$DISPLAY" -e XAUTHORITY=/workcell/connection
        --mount "type=bind,src=$authorization/connection,dst=/workcell/connection,readonly"
        --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly)
}
