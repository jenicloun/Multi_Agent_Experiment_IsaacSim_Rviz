#!/usr/bin/env bash
# 설치한 이미지와 필요한 기본 계층을 함께 저장한다. 실행 세션과 화면 인증 정보는 제외한다.
set -euo pipefail
source "$(dirname "$0")/environment.sh"
case "${1:-simulation}" in
    simulation) filename=robot_packing_simulation.tar.gz ;;
    rviz) image="$rviz_image"; filename=robot_packing_rviz.tar.gz ;;
    *) echo '사용법  bash save_image.sh [simulation|rviz]' >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || { echo '이미지를 한 번에 하나씩 선택하세요.' >&2; exit 2; }
require_docker
docker image inspect "$image" >/dev/null 2>&1 || {
    echo "설치된 이미지가 없습니다. 먼저 $image 이미지를 준비하세요." >&2
    exit 2
}
directory="$workspace/images"
mkdir -p "$directory"
cd "$directory"
if [[ -e "$filename" || -L "$filename" || -e "$filename.sha256" || -L "$filename.sha256" ]]; then
    echo "$directory 에 같은 이름의 저장 파일 또는 검사표가 있습니다. 덮어쓰지 않습니다." >&2
    exit 2
fi
partial="$(mktemp .saving.XXXXXXXX)"
trap 'unlink "$partial" 2>/dev/null || true' EXIT
echo "설치 이미지 내보내기 · $image"
df -h "$directory"
docker image save "$image" | gzip -1 -n > "$partial"
gzip -t "$partial"
ln "$partial" "$filename"
(set -C; sha256sum "$filename" > "$filename.sha256")
echo "저장 완료 · $directory/$filename"
echo "검사표 · $directory/$filename.sha256"
