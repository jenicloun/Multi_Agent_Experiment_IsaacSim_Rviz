# 소스 패키지로 설치하고 이미지 준비하기

GitHub에서 내려받은 폴더에 `run.sh`와 `check.sh`가 있으면 [빠른 시작](README.md)으로 바로 실행할 수 있습니다. 이 문서는 별도 압축 파일을 받은 경우, Docker 이미지 준비와 문제 해결 방법을 다룹니다.

## 1. 소스와 실행 환경 확인

`robot_packing_installer.tar.gz`를 별도로 받았다면 함께 제공된 `.sha256` 파일로 전송 중 손상 여부를 확인할 수 있습니다. 두 파일을 같은 폴더에 놓고 기존 `robot_packing` 폴더가 없는 곳에서 실행합니다.

```bash
sha256sum -c robot_packing_installer.tar.gz.sha256 &&
tar -xzf robot_packing_installer.tar.gz &&
cd robot_packing &&
bash check.sh
```

이미 소스 폴더 안에 있다면 `bash check.sh`만 실행합니다. 이 검사는 네트워크나 GPU 없이 할 수 있습니다. Python 3이 있으면 동작 기록과 RViz 부품도 검사합니다. Docker 이미지와 실행 자료를 처음 준비할 때는 인터넷 연결이 필요합니다.

- Linux x86_64에서 Docker Engine과 Bash를 사용합니다. 화면을 보려면 로컬 X11 또는 XWayland 세션과 `xauth`가 필요합니다.
- Isaac Sim의 [시스템 요구 사항](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/requirements.html)에서 지원하는 운영체제와 GPU, 메모리, 저장 공간을 확인하세요. 이미지 저장과 압축 작업에는 추가 여유 공간을 확보하세요.
- [NVIDIA의 컨테이너 설치 안내](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html)에서 드라이버, NVIDIA Container Toolkit과 이용 조건을 확인하세요. `ACCEPT_EULA=Y`는 약관에 동의한 경우에만 사용합니다.
- [ROS 2 Jazzy 데스크톱 이미지](https://github.com/osrf/docker_images/blob/master/ros/jazzy/ubuntu/noble/desktop/Dockerfile)를 기반으로 하는 RViz 전용 실행은 NVIDIA GPU가 없어도 됩니다.

```bash
docker info
docker system df
df -h .
command -v xauth
echo "$DISPLAY"
```

Isaac Sim을 사용한다면 `nvidia-smi`로 GPU 인식 여부도 확인합니다.

## 2. 로컬에서 실행

| 목적 | 소스에서 Docker로 실행 | 설치된 프로그램으로 실행 |
| --- | --- | --- |
| 성공한 동작 재생 | `ACCEPT_EULA=Y bash run.sh playback` | `bash run_installed.sh playback` |
| 물리 계산 다시 실행 | `ACCEPT_EULA=Y bash run.sh physics` | `bash run_installed.sh physics` |
| 마지막 물리 결과 확인 | `ACCEPT_EULA=Y bash check.sh result` | `bash check.sh installed` |
| RViz 독립 재생 | `bash run_rviz.sh playback` | `bash run_rviz.sh --installed playback` |
| 진행 중인 물리 상태 표시 | `bash run_rviz.sh live` | `bash run_rviz.sh --installed live` |

소스 폴더의 Docker 실행 스크립트는 이미지가 없으면 최초 실행 시 빌드합니다. Docker Hub에서 복사한 실행 도구는 해당 저장소에서 이미지를 받습니다. 로컬에 같은 태그의 이전 이미지가 있으면 그 이미지를 사용합니다. 소스를 변경했다면 3단계의 명령으로 해당 이미지를 다시 빌드하세요.

설치형은 `~/isaacsim`의 `python.sh`와 `VERSION`을 찾습니다. 위치가 다르면 `ISAAC_SIM_ROOT`를 지정하세요. RViz 설치형은 `/opt/ros/jazzy`를 사용합니다.

```bash
ISAAC_SIM_ROOT=/path/to/isaacsim bash run_installed.sh playback --speed 2
```

실시간 표시는 두 프로그램이 같은 저장 공간을 읽어야 합니다. Docker로 실행한 Isaac Sim은 Docker RViz와, 설치형 Isaac Sim은 설치형 RViz와 연결합니다.

## 3. 배포자가 이미지 준비하기

두 이미지는 서로 다른 태그를 사용합니다. 두 태그를 같은 저장소에 두면 사용자가 처음 저장한 저장소 이름으로 두 프로그램을 모두 실행할 수 있습니다.

Docker Hub의 짧은 설명란에는 다음 문장을 사용할 수 있습니다.

> Husky, Jackal, UR5e가 물체 6개를 분류하고 두 상자를 운반하는 과정을 Isaac Sim과 RViz에서 재현합니다.

| 용도 | 기본 이미지 | 로컬 이미지 이름 | 설치 설명서 |
| --- | --- | --- | --- |
| Isaac Sim | `nvcr.io/nvidia/isaac-sim:6.0.1` | `robot-packing:isaac-sim-6.0.1` | [Dockerfile](Dockerfile) |
| RViz | `osrf/ros:jazzy-desktop` | `robot-packing:rviz-jazzy` | [rviz/Dockerfile](rviz/Dockerfile) |

두 이미지에 `/workcell/application/launcher/` 폴더가 포함됩니다. [실행 도구용 안내서](docs/launcher.md), 실행 스크립트와 검사표만 호스트로 복사합니다. 로봇 모델과 동작 기록은 컨테이너 안에서 사용합니다.

이미지를 다시 빌드하려면 소스 폴더에서 필요한 명령만 실행합니다.

```bash
ACCEPT_EULA=Y bash install.sh
docker build --network=none -f rviz/Dockerfile -t robot-packing:rviz-jazzy .
```

배포 전에 각 이미지를 실행해 동작과 완료 상태를 확인하세요.

```bash
ACCEPT_EULA=Y bash run.sh playback --speed 8 --exit-when-finished
ACCEPT_EULA=Y bash run.sh physics --headless
ACCEPT_EULA=Y bash check.sh result
bash run_rviz.sh playback --speed 8 --exit-when-finished
```

[모델별 고지문](licenses/README.md)과 [그리퍼 형상에 관한 NVIDIA 고지문](physics/models/robotiq_gripper/LICENSE.md)을 포함해 기본 이미지와 각 모델의 재배포 권한을 확인한 후 공유하세요. 빌드 및 실행 스크립트는 이미지를 외부 저장소에 업로드하지 않습니다.

## 4. Docker Hub 이미지를 별도로 공유받은 경우

이미지를 제공한 사람이 Docker Hub 저장소 이름과 태그를 알려준 경우에만 이 단계를 사용하세요. `repository`를 해당 `계정명/저장소명`으로 바꾸고 필요한 태그를 고릅니다. 다음은 RViz 이미지에서 실행 도구를 가져오는 예입니다. Isaac Sim만 사용한다면 `tag=isaac-sim-6.0.1`로 바꾸세요.

`robot-packing` 폴더가 없는 위치에서 아래 명령을 한 번 실행합니다. [이미지를 내려받은 뒤](https://docs.docker.com/reference/cli/docker/image/pull/) [시작하지 않은 임시 컨테이너](https://docs.docker.com/reference/cli/docker/container/create/)에서 [실행 도구를 복사](https://docs.docker.com/reference/cli/docker/container/cp/)합니다. 원래 개발 작업공간과 별도 소스 다운로드는 필요하지 않습니다.

```bash
(
  set -eu
  repository='계정명/저장소명'
  tag=rviz-jazzy
  image="$repository:$tag"
  docker pull "$image"
  mkdir robot-packing
  container=$(docker create --network none "$image")
  trap 'docker rm "$container" >/dev/null' EXIT
  docker cp "$container:/workcell/application/launcher/." robot-packing/
  printf '%s\n' "$repository" > robot-packing/repository.txt
  cd robot-packing
  bash check.sh
)
```

검사값이 일치한다는 메시지가 나오면 실행 폴더로 이동합니다. 다음부터는 이 폴더에서 원하는 명령만 실행하면 됩니다.

```bash
cd robot-packing
```

다른 모드에 필요한 이미지가 없으면 실행 도구가 `repository.txt`에 저장한 저장소에서 해당 태그를 받습니다. 이미지 다운로드가 끝나면 외부 네트워크를 차단한 컨테이너에서 시뮬레이션을 실행합니다.

실행 도구 폴더에서는 2단계의 Docker 명령을 사용합니다. `--installed` 옵션은 전체 소스가 있는 경우에만 사용할 수 있습니다.

## 5. 인터넷 연결 없이 옮기기

설치한 이미지를 파일로 저장하려면 사용할 이미지를 선택합니다. 같은 이름의 파일이 있으면 저장을 중단합니다.

```bash
bash save_image.sh simulation
bash save_image.sh rviz
```

출력된 압축 파일과 검사표, 소스 설치 자료를 함께 옮깁니다. 이미지 파일을 둔 폴더에서 다음 명령을 실행합니다. RViz만 옮긴 경우 `simulation`을 `rviz`로 바꾸세요.

```bash
sha256sum -c robot_packing_simulation.tar.gz.sha256 &&
docker image load -i robot_packing_simulation.tar.gz
```

소스 폴더로 이동하고 2단계의 Docker 명령으로 실행합니다. 실행 중인 화면 인증 정보, 임시 폴더와 마지막 상태를 저장하는 Docker 볼륨은 내보내는 이미지에 포함되지 않습니다.

## 6. 자주 확인할 사항

| 증상 | 확인할 항목 |
| --- | --- |
| 이미지가 없거나 다운로드가 실패함 | `docker info`, 저장소 주소, 태그, 접근 권한, 네트워크와 여유 공간을 확인합니다. |
| 창이 열리지 않음 | 로컬 그래픽 세션에서 `DISPLAY`, `XAUTHORITY`와 `xauth`를 확인합니다. Isaac Sim을 화면 없이 실행할 때는 `--headless`를 사용합니다. RViz는 화면이 필요합니다. |
| 같은 이름의 컨테이너가 실행 중 | `docker ps`에서 실행 상태를 확인하고 기존 창을 먼저 닫습니다. |
| 설치 자료의 검사값이 다름 | 빈 폴더에 다시 압축을 풀고 `bash check.sh`를 실행합니다. |
| RViz가 이전 상태를 표시함 | Isaac Sim이 `physics` 모드에서 작업을 시작했는지와 두 실행 방식이 같은지 확인합니다. |

Docker는 `robot-packing-state` 볼륨에 최근 물리 상태와 그래픽 캐시를 보관합니다. 독립 설치형은 소스 폴더의 `.runtime`을 사용합니다. 상위 ROS 작업공간에 `.runtime/COLCON_IGNORE`가 있으면 `../.runtime/robot_packing`을 사용합니다.
