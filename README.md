# Multi-Robot Packing Simulation with Isaac Sim and RViz

Husky and Jackal bring four items to Table 1, where two more items are waiting. A UR5e arm sorts **all six items into two boxes**. The two mobile robots then coordinate their routes through a shared corridor to deliver both boxes to Table 3.

| Isaac Sim | RViz · ROS 2 Jazzy |
| :---: | :---: |
| ![Two Piper arms hand off items, the UR5e packs them, and the mobile robots deliver the boxes in Isaac Sim.](docs/media/isaac-sim.gif) | ![RViz shows the same handoff, packing, and delivery sequence with a blue route for Husky and an orange route for Jackal.](docs/media/rviz.gif) |

Both clips show the same **dual-arm handoff, sorting, transport, and delivery** at increased speed. In RViz, blue marks Husky’s route and orange marks Jackal’s.

## Quick start with RViz

Use RViz to replay the recorded run on a Linux x86_64 desktop. You need Docker Engine, Bash, `xauth`, and a local X11 or XWayland session. RViz can run without Isaac Sim or an NVIDIA GPU.

Clone the repository and enter the project folder.

```bash
git clone https://github.com/jenicloun/Multi_Agent_Experiment_IsaacSim_Rviz.git
cd Multi_Agent_Experiment_IsaacSim_Rviz
```

If you used **Code → Download ZIP**, extract the archive and open a terminal in the folder containing `run_rviz.sh`.

Check the files and start playback. The first run downloads the ROS 2 Jazzy base image and builds the RViz image.

```bash
bash check.sh &&
bash run_rviz.sh playback --speed 2
```

The saved views in **Views** have Korean labels. In order, they show the corridor, an overhead view, and close-ups of Tables 1, 2, and 3. Use **Displays** to show or hide the routes and walls. The terminal shows `DONE` when playback finishes.

## Run Isaac Sim with Docker

You need an NVIDIA GPU, a compatible driver, and the NVIDIA Container Toolkit. Review the [Isaac Sim 6.0.1 container requirements and license terms](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html). Set `ACCEPT_EULA=Y` only if you accept the terms. The launcher builds the image on first use.

### Replay the recorded motion

```bash
ACCEPT_EULA=Y bash run.sh playback
```

Use **Pause** and **Play** on the bottom toolbar to control playback. Drag the timeline to jump to a particular moment or select **Next step** to skip to the next stage.

### Run the physics simulation

Close the playback window. In the first terminal, start a new simulation to calculate robot motion and object contact from the saved routes and joint commands.

```bash
ACCEPT_EULA=Y bash run.sh physics
```

Once the robots start moving, you can follow the run in RViz. Open a second terminal in the same folder and run the following command.

```bash
bash run_rviz.sh live
```

The task is complete when Isaac Sim shows `Verified`, `Sorted 6/6`, and `Delivered 2/2`. Close the window and check the latest result.

```bash
ACCEPT_EULA=Y bash check.sh result
```

## Use locally installed applications

| Task | Command |
| --- | --- |
| Replay in RViz with ROS 2 Jazzy | `bash run_rviz.sh --installed playback` |
| Replay in Isaac Sim 6.0.1 | `bash run_installed.sh playback` |
| Run the physics simulation | `bash run_installed.sh physics` |
| Follow the simulation live in RViz | `bash run_rviz.sh --installed live` |
| Check the latest physics result | `bash check.sh installed` |

For live viewing, run both applications in Docker or both from local installations. The launchers look for Isaac Sim in `~/isaacsim` and ROS 2 Jazzy in `/opt/ros/jazzy`. If you installed Isaac Sim elsewhere, set `ISAAC_SIM_ROOT` to its installation directory.

## Launch options

- `--speed 2` doubles the playback speed. Both players support `0.5`, `1`, `2`, `4`, and `8` in `playback` mode.
- `--exit-when-finished` closes the window when the task ends.
- `--headless` runs Isaac Sim without a window. It still requires a GPU.

## Documentation

[Installation and troubleshooting](INSTALL.md) · [Robot roles and task sequence](SIMULATION.md) · [File guide](FILES.md) · [Checking results](verification/README.md) · [Model sources and licenses](licenses/README.md)
