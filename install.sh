#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/environment.sh"
if [[ $# != 0 ]]; then
    echo '사용법  ACCEPT_EULA=Y bash install.sh' >&2
    exit 2
fi
require_agreement
require_docker
bash "$root/check.sh" files
echo 'NVIDIA Isaac Sim 6.0.1과 로봇 작업 자료를 Docker 이미지에 설치합니다.'
docker build --network=none --tag "$image" --file "$root/Dockerfile" "$root"
echo "설치 완료 · $image"
