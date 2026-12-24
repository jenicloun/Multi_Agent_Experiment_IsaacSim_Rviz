# File guide

Start with the [quick start](README.md) to run the project. See [Installation and troubleshooting](INSTALL.md) to build Docker images and [How the robots pack and deliver the boxes](SIMULATION.md) to follow the task sequence.

## Launch scripts and documentation

| File | Purpose |
| --- | --- |
| [run.sh](run.sh) | Starts Isaac Sim playback or the physics simulation in Docker. Builds a missing image when run from source. |
| [install.sh](install.sh), [Dockerfile](Dockerfile) | Build the simulation image from the official Isaac Sim image and check the included files. |
| [run_installed.sh](run_installed.sh) | Starts a local installation of Isaac Sim. |
| [run_rviz.sh](run_rviz.sh) | Starts RViz for recorded playback or live viewing. |
| [check.sh](check.sh) | Checks the package or the latest physics result. |
| [save_image.sh](save_image.sh) | Saves a Docker image as a compressed archive for transfer to another computer. |
| [environment.sh](environment.sh) | Sets paths and image names and checks Docker access and the display connection. |
| [start_simulation.sh](start_simulation.sh) | Creates a temporary directory for each run and starts the selected program. |
| [desktop.py](desktop.py) | Sets up the Isaac Sim viewport and playback controls. |
| [docs/launcher.md](docs/launcher.md) | Provides instructions for the launcher folder extracted from a Docker image. |
| `docs/media/` | Contains the Isaac Sim and RViz GIFs shown in the README. |

A `Dockerfile` describes how to build an image. The `.dockerignore` file excludes files from the build context. The `COLCON_IGNORE` marker tells the ROS build tool to skip this directory when scanning a parent workspace for packages.

## Playback and visualization

| File | Purpose |
| --- | --- |
| [playback/replay.py](playback/replay.py) | Controls playback, pause, and seeking. Updates positions and orientations in the scene. |
| [playback/motion.py](playback/motion.py) | Reads recorded poses and the task timeline and checks the final state. |
| `playback/workcell_scene.usdc` | Contains the 3D scene with the corridor, tables, robots, and objects. |
| `playback/robot_motion.bin` | Stores the 3D position and orientation of each moving part at each sample. |
| `playback/task_timeline.json` | Defines playback timing, eight task stages, activity changes, and planned routes. |
| [rviz/show.py](rviz/show.py), [rviz/parts.py](rviz/parts.py) | Prepare meshes, poses, and route markers for RViz. |
| `rviz/workcell_parts.zip`, `rviz/workcell.rviz` | Contain the display meshes, saved views, and display settings. |
| [rviz/start_rviz.sh](rviz/start_rviz.sh), [rviz/Dockerfile](rviz/Dockerfile) | Configure and start the standalone RViz environment. |

## Physics simulation

All paths in this section are relative to `physics/`.

| Topic | Where to look |
| --- | --- |
| Startup and completion | [planning/simulation.py](physics/planning/simulation.py) initializes the robots and physics engine. [planning/runtime.py](physics/planning/runtime.py) sets the initial conditions and checks the final result. |
| Corridor and object layout | `workcell/map.json` identifies the map files. `workcell/layout.yaml` defines table dimensions. `workcell/starting_positions.json` stores the initial robot and object poses. The `measurements/` and `maps/` directories under `workcell/` define the boundaries and navigable space. |
| Routes and commands | `workcell/approved_routes.json` stores route segments, `workcell/control_schedule.json` stores commands and timing, and `workcell/body_names.json` sets the order of moving parts. [planning/control_clock.py](physics/planning/control_clock.py) determines when to issue commands. |
| Mobile robots | `models/husky_panda/` and `models/jackal_piper/` each contain a `robot_assembly.usdc` model, a `description.urdf` joint description, `drive.yaml` for wheel control, and `mounts.yaml` for range sensors. |
| Sorting arm and gripper | `models/ur5e/` contains the stationary arm. `models/robotiq_gripper/` contains the finger geometry and joint data, including the surface arrays in `gripper_surface.npz`. |
| Navigation | `planning/planner.py` handles routes. `planning/coordinator.py` and `planning/follower.py` coordinate and track robot motion. `planning/dock_curve.py` computes the final approach to each table. |
| Collision checks | `packing/path_conflicts.py` checks for route conflicts. `packing/swept_schedule.py` reserves the space that a moving robot and its arms will occupy. `packing/swept_execution.py` controls when each robot moves or waits. |
| Handoffs and sorting | [packing/packing_task.py](physics/packing/packing_task.py) coordinates the task. In the same folder, `grasp.py` and `grasp_pose.py` handle picking and placing, `handles.py` handles box grips, and `stack_support.py` checks the stability of stacked items. |
| Sensing and state updates | `jackal_piper/puck_laser.py` simulates laser range measurements. `transport/articulation.py` reads joint states. `packing/live_state.py` shares the latest physics state. |

Files ending in `.py` contain Python code. Files ending in `.sh` are shell scripts. The `.json` and `.yaml` files hold settings and recorded data. The `.sha256` files list checksums used to detect changes or damage. See [Checking results](verification/README.md) for details.
