# 다중 로봇 협동 포장 시뮬레이션

Husky와 Jackal이 물체를 작업대 1로 가져오면 UR5e가 **물체 6개를 상자 2개에 나눠 담습니다.** 두 이동 로봇은 같은 복도에서 서로의 경로를 조정하며 상자를 작업대 3까지 운반합니다.

| Isaac Sim | RViz · ROS 2 Jazzy |
| :---: | :---: |
| ![Isaac Sim에서 Piper 양팔이 물체를 건네고 UR5e가 분류한 뒤 두 로봇이 상자를 옮기는 모습](docs/media/isaac-sim.gif) | ![RViz에서 같은 작업과 Husky의 파란 경로, Jackal의 주황 경로를 보여 주는 모습](docs/media/rviz.gif) |

두 영상은 같은 작업에서 **양팔 인계 → 분류 → 운반 → 상자 내려놓기**를 발췌해 빠르게 재생합니다. RViz의 파란 선은 Husky, 주황 선은 Jackal의 주행 경로입니다.

## RViz로 바로 재생하기

Linux x86_64 데스크톱에서 Docker Engine, Bash, `xauth`와 로컬 X11 또는 XWayland 화면이 필요합니다. RViz 단독 재생은 NVIDIA GPU나 Isaac Sim 없이도 가능합니다.

1. GitHub에서 **Code → Download ZIP**으로 내려받아 압축을 풀거나 저장소를 복제합니다.
2. `README.md`와 `run_rviz.sh`가 있는 폴더에서 터미널을 엽니다.
3. 아래 두 줄을 실행합니다. 처음에는 스크립트가 ROS 2 Jazzy 기본 이미지를 받아 RViz 실행 환경을 만듭니다.

```bash
bash check.sh &&
bash run_rviz.sh playback --speed 2
```

RViz 창에 로봇과 작업대가 나타나면 **Views**에서 복도 전체, 수직 상단 또는 작업대별 시점을 선택하세요. **Displays**에서 경로와 벽면을 켜고 끌 수 있습니다. 재생이 끝나면 터미널에 `상태 DONE`이 표시됩니다.

## Isaac Sim으로 실행하기

NVIDIA GPU와 드라이버, NVIDIA Container Toolkit이 필요합니다. [Isaac Sim 6.0.1의 설치 조건과 약관](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html)을 확인하고 동의한 경우에만 `ACCEPT_EULA=Y`를 사용하세요. 첫 실행 시 필요한 Docker 이미지를 만듭니다.

### 저장된 동작을 다시 보려면

```bash
ACCEPT_EULA=Y bash run.sh playback
```

화면 아래의 **Pause / Play**로 재생을 멈추거나 이어 봅니다. 시간 막대를 움직여 원하는 시점으로 이동하거나 **Next step**으로 다음 동작을 볼 수 있습니다.

### 주행과 물체 접촉을 다시 계산하려면

재생 창을 닫고 첫 번째 터미널에서 물리 시뮬레이션을 시작합니다.

```bash
ACCEPT_EULA=Y bash run.sh physics
```

작업이 시작되면 같은 폴더에서 두 번째 터미널을 열어 RViz로 진행 상황을 볼 수 있습니다.

```bash
bash run_rviz.sh live
```

Isaac Sim에 `Verified`, `Sorted 6/6`, `Delivered 2/2`가 표시되면 완료입니다. 창을 닫고 아래 명령으로 마지막 결과를 확인합니다.

```bash
ACCEPT_EULA=Y bash check.sh result
```

## 이미 설치한 프로그램 사용하기

| 작업 | 명령 |
| --- | --- |
| ROS 2 Jazzy로 재생 | `bash run_rviz.sh --installed playback` |
| Isaac Sim 6.0.1로 재생 | `bash run_installed.sh playback` |
| 물리 시뮬레이션 | `bash run_installed.sh physics` |
| 진행 중인 물리 상태를 RViz에서 보기 | `bash run_rviz.sh --installed live` |
| 마지막 물리 결과 확인 | `bash check.sh installed` |

실시간 표시에는 두 프로그램을 모두 Docker로 실행하거나 모두 설치형으로 실행하세요. 설치형은 `~/isaacsim`과 `/opt/ros/jazzy`를 사용합니다. Isaac Sim의 위치가 다르면 `ISAAC_SIM_ROOT`를 지정하세요.

- `--speed 2`는 재생 속도를 바꿉니다. `playback`에서 0.5, 1, 2, 4, 8배속을 선택할 수 있습니다.
- `--exit-when-finished`는 완료 후 창을 닫습니다.
- `--headless`는 Isaac Sim을 화면 없이 실행합니다. GPU가 필요합니다.

## 더 알아보기

[설치와 문제 해결](INSTALL.md) · [로봇별 작업 순서](SIMULATION.md) · [파일별 역할](FILES.md) · [결과 확인](verification/README.md) · [모델 출처와 이용 조건](licenses/README.md)
