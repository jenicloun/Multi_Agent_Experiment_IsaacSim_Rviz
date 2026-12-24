# Multi-Robot Packing Launcher

Run the commands below from the launcher folder you copied out of the Docker image. You need Linux x86_64 and Docker Engine. To open a window, you also need a local X11 or XWayland session and `xauth`.

## Replay in RViz

```bash
bash check.sh
bash run_rviz.sh playback --speed 2
```

RViz replays the recorded motion. Choose a table in **Views** for a closer look. If a required image is missing, the launcher pulls it from the Docker Hub repository listed in `repository.txt`.

## Run Isaac Sim

You need an NVIDIA GPU, a compatible driver, and the NVIDIA Container Toolkit. Set `ACCEPT_EULA=Y` only if you accept the [NVIDIA license terms](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html).

| Task | Command |
| --- | --- |
| Replay the recorded motion | `ACCEPT_EULA=Y bash run.sh playback` |
| Run the physics simulation | `ACCEPT_EULA=Y bash run.sh physics` |
| Follow the physics run in RViz from a second terminal | `bash run_rviz.sh live` |
| Check the result after the simulation finishes | `ACCEPT_EULA=Y bash check.sh result` |

The task is complete when Isaac Sim shows `Verified`, `Sorted 6/6`, and `Delivered 2/2`. Use `bash run.sh --help` or `bash run_rviz.sh --help` to see the available options.

The image includes model notices in `/workcell/application/licenses/` and the gripper notice in `/workcell/application/physics/models/robotiq_gripper/LICENSE.md`.
