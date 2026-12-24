# 로봇 협동 포장 시뮬레이션 실행 도구

Docker 이미지에서 복사한 이 폴더에서 명령을 실행하세요. Linux x86_64와 Docker Engine이 필요합니다. 화면을 표시하려면 X11 또는 XWayland 세션과 `xauth`도 필요합니다.

```bash
bash check.sh
bash run_rviz.sh playback --speed 2
```

RViz는 저장된 동작을 재생합니다. `Views`에서 작업대별 시점을 고를 수 있습니다. 필요한 이미지가 없으면 `repository.txt`에 지정한 Docker Hub 저장소에서 받습니다.

Isaac Sim을 사용하려면 NVIDIA GPU, 드라이버와 NVIDIA Container Toolkit이 필요합니다. [이용 조건](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html)에 동의한 경우에만 `ACCEPT_EULA=Y`를 설정하세요.

| 목적 | 명령 |
| --- | --- |
| Isaac Sim 재생 | `ACCEPT_EULA=Y bash run.sh playback` |
| 물리 계산 | `ACCEPT_EULA=Y bash run.sh physics` |
| 물리 계산이 진행되는 동안 다른 터미널에서 RViz로 보기 | `bash run_rviz.sh live` |
| 계산이 끝난 뒤 결과 확인 | `ACCEPT_EULA=Y bash check.sh result` |

Isaac Sim에 `Verified`, `Sorted 6/6`, `Delivered 2/2`가 표시되면 작업이 끝났습니다. `bash run.sh --help`와 `bash run_rviz.sh --help`로 옵션을 확인할 수 있습니다. 모델별 고지문은 이미지의 `/workcell/application/licenses/`와 `/workcell/application/physics/models/robotiq_gripper/LICENSE.md`에 있습니다.
