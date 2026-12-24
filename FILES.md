# 파일을 찾는 법

처음 실행할 때는 [빠른 시작](README.md)을, Docker 이미지 준비와 문제 해결은 [설치 안내](INSTALL.md)를, 로봇의 작업 순서는 [설계 설명](SIMULATION.md)을 참고하세요. 아래 표는 소스 패키지의 파일을 기준으로 합니다.

## 처음 실행할 때

| 파일 | 하는 일 |
| --- | --- |
| [run.sh](run.sh) | Docker에서 재생 또는 물리 실행을 시작합니다. 이미지가 없으면 설치합니다. |
| [install.sh](install.sh), [Dockerfile](Dockerfile) | 공식 Isaac Sim 이미지에 필요한 파일을 복사하고 검사합니다. |
| [run_installed.sh](run_installed.sh) | 컴퓨터에 설치한 Isaac Sim을 사용합니다. |
| [run_rviz.sh](run_rviz.sh) | RViz에서 독립 재생 또는 실시간 표시를 시작합니다. |
| [check.sh](check.sh) | 설치 자료나 마지막 물리 실행 결과를 확인합니다. |
| [save_image.sh](save_image.sh) | 설치한 Docker 이미지를 옮기기 위한 압축 파일을 만듭니다. |
| [environment.sh](environment.sh) | 실행 위치와 화면 연결, Docker 이용 조건을 확인합니다. |
| [start_simulation.sh](start_simulation.sh) | 실행마다 임시 폴더를 만들고 선택한 프로그램으로 연결합니다. |
| [desktop.py](desktop.py) | Isaac Sim의 기본 화면과 조작 막대를 구성합니다. |
| [docs/launcher.md](docs/launcher.md) | Docker 이미지에서 복사한 실행 도구 전용 안내서입니다. |
| `docs/media/` | README에서 재생하는 Isaac Sim과 RViz GIF 두 개입니다. |

`Dockerfile`은 Docker의 설치 설명서입니다. `.dockerignore`는 설치할 때 보내지 않을 자료를 정합니다. `COLCON_IGNORE`는 상위 ROS 작업공간이 이 폴더를 새 로봇 패키지로 인식하지 않도록 하는 표준 파일입니다.

## 동작 재생과 화면 표시

| 폴더와 파일 | 내용 |
| --- | --- |
| [playback/replay.py](playback/replay.py) | 재생, 멈춤, 시간 이동, 장면의 위치와 회전 갱신 |
| [playback/motion.py](playback/motion.py) | 부품 자세와 작업 시간표 읽기, 종료 상태 검사 |
| `playback/workcell_scene.usdc` | 로봇, 물체, 작업대와 복도가 들어 있는 3차원 장면 |
| `playback/robot_motion.bin` | 시점별 3차원 위치와 방향을 저장한 숫자 자료 |
| `playback/task_timeline.json` | 재생 시간, 주요 동작 여덟 구간, 작업 상태와 예측 경로 |
| [rviz/show.py](rviz/show.py), [rviz/parts.py](rviz/parts.py) | RViz에 표시할 부품과 위치, 예측 경로 구성 |
| `rviz/workcell_parts.zip`, `rviz/workcell.rviz` | RViz에서 그릴 부품 형상과 화면 설정 |
| [rviz/start_rviz.sh](rviz/start_rviz.sh), [rviz/Dockerfile](rviz/Dockerfile) | RViz 전용 실행 환경과 설치 방법 |

## 물리 시뮬레이션을 읽는 순서

아래 표의 경로는 `physics` 폴더가 기준입니다.

| 찾는 내용 | 파일과 역할 |
| --- | --- |
| 실행의 시작과 끝 | [planning/simulation.py](physics/planning/simulation.py)가 로봇과 물리 엔진을 준비합니다. [planning/runtime.py](physics/planning/runtime.py)가 시작 조건을 고정하고 완료를 검사합니다. |
| 복도와 물체 배치 | `workcell/map.json`, `workcell/layout.yaml`, `workcell/starting_positions.json`에 지도, 작업대 치수, 로봇과 물체의 시작 자세가 있습니다. `measurements`는 경계를, `maps`는 이동 가능한 영역을 담습니다. |
| 이동 경로와 명령 | `workcell/approved_routes.json`은 구간별 경로, `workcell/control_schedule.json`은 명령과 시각, `workcell/body_names.json`은 동작하는 부품의 순서입니다. [planning/control_clock.py](physics/planning/control_clock.py)가 발행할 명령을 선택합니다. |
| 로봇 조립 | `models/husky_panda`와 `models/jackal_piper`의 `robot_assembly.usdc`는 실제로 불러오는 3차원 모델입니다. `description.urdf`는 관절 연결, `drive.yaml`은 주행 설정, `mounts.yaml`은 거리 센서 설정을 담습니다. |
| 분류 팔과 그리퍼 | `models/ur5e`는 고정 팔, `models/robotiq_gripper`는 손가락 모양과 관절 정보를 담습니다. `gripper_surface.npz`는 그리퍼 표면을 나타내는 숫자 배열입니다. |
| 이동 조정 | `planning/planner.py`는 이동 경로를 다루고 `coordinator.py`와 `follower.py`는 로봇의 위치와 주행 상태를 다룹니다. `dock_curve.py`는 작업대 접근 곡선을 계산합니다. |
| 공간 충돌 검사 | `packing/path_conflicts.py`는 경로 간 충돌, `swept_schedule.py`는 이동할 때 차체와 팔이 지나는 공간의 사용 시간, `swept_execution.py`는 실제 진행과 대기를 관리합니다. |
| 인계와 분류 | [packing/packing_task.py](physics/packing/packing_task.py)가 작업 순서를 정합니다. `grasp.py`와 `grasp_pose.py`는 물체를 집고 놓을 때의 자세, `handles.py`는 상자 손잡이, `stack_support.py`는 쌓은 물체의 지지 상태를 확인합니다. |
| 위치 측정과 상태 공유 | `jackal_piper/puck_laser.py`는 모의 레이저 거리 측정, `transport/articulation.py`는 관절 상태, `packing/live_state.py`는 마지막 물리 상태 전달을 담당합니다. |

`.py`는 Python 코드, `.sh`는 실행 명령 묶음입니다. `.json`과 `.yaml`은 사람이 읽을 수 있는 설정과 기록입니다. `.sha256`은 파일이 바뀌거나 손상됐는지 확인하는 검사표입니다. 자세한 대조 방법은 [검증 문서](verification/README.md)를 참조하세요.
