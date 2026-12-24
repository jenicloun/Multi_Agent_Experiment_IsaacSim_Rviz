# Installation and troubleshooting

If the folder you downloaded from GitHub contains `run.sh` and `check.sh`, start with the [quick start](README.md). This guide also covers the standalone source archive, Docker image builds, and offline setup.

## 1. Check the source files and host system

If you received `robot_packing_installer.tar.gz` separately, place it next to its `.sha256` checksum file. In a directory that does not already contain a `robot_packing` folder, run the following commands.

```bash
sha256sum -c robot_packing_installer.tar.gz.sha256 &&
tar -xzf robot_packing_installer.tar.gz &&
cd robot_packing &&
bash check.sh
```

If you already have the source folder, run `bash check.sh` from its root. This check works offline without a GPU. With Python 3 available, it also checks the motion data and RViz meshes. The first Docker build needs internet access to download any missing base images.

- **Desktop** — Use Linux x86_64 with Bash and Docker Engine. Opening a window requires a local X11 or XWayland session and `xauth`.
- **Isaac Sim** — Check the [system requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/requirements.html) for supported operating systems, GPUs, memory, and storage. Allow extra disk space for Docker images and compressed archives.
- **NVIDIA runtime** — Follow [NVIDIA’s container installation guide](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html) for the driver, NVIDIA Container Toolkit, and license terms. Set `ACCEPT_EULA=Y` only if you accept the terms.
- **RViz** — The RViz image uses the [ROS 2 Jazzy desktop image](https://github.com/osrf/docker_images/blob/master/ros/jazzy/ubuntu/noble/desktop/Dockerfile) and can run without an NVIDIA GPU.

To check Docker, available disk space, and the local display, run the following commands.

```bash
docker info
docker system df
df -h .
command -v xauth
echo "$DISPLAY"
```

For Isaac Sim, also run `nvidia-smi` to confirm that the system detects the GPU.

## 2. Choose how to run the simulation

| Task | Docker | Local installation |
| --- | --- | --- |
| Replay in Isaac Sim | `ACCEPT_EULA=Y bash run.sh playback` | `bash run_installed.sh playback` |
| Run the physics simulation | `ACCEPT_EULA=Y bash run.sh physics` | `bash run_installed.sh physics` |
| Check the latest physics result | `ACCEPT_EULA=Y bash check.sh result` | `bash check.sh installed` |
| Replay in RViz | `bash run_rviz.sh playback` | `bash run_rviz.sh --installed playback` |
| Follow the physics run in RViz | `bash run_rviz.sh live` | `bash run_rviz.sh --installed live` |

When you run from source, the launch scripts build any missing Docker images. A launcher copied from a shared image pulls missing images from the configured Docker Hub repository. Both methods reuse an existing local image with the same tag. If you change the source, rebuild the affected image using the commands in section 3.

The local Isaac Sim launcher looks for `python.sh` and `VERSION` in `~/isaacsim`. The local RViz launcher uses `/opt/ros/jazzy`. To use a different Isaac Sim directory, replace the example path below with your installation path.

```bash
ISAAC_SIM_ROOT=/path/to/isaacsim bash run_installed.sh playback --speed 2
```

Live viewing requires both programs to read the same state file. Pair Docker with Docker or use local installations for both applications.

## 3. Build the Docker images

The two applications use different image tags. Keeping both tags in the same Docker Hub repository lets users configure a single repository name for both launchers.

Suggested Docker Hub description

> Replay a six-item packing task in Isaac Sim and RViz as Husky, Jackal, and UR5e sort the items and deliver two boxes.

| Application | Base image | Local image tag | Build file |
| --- | --- | --- | --- |
| Isaac Sim | `nvcr.io/nvidia/isaac-sim:6.0.1` | `robot-packing:isaac-sim-6.0.1` | [Dockerfile](Dockerfile) |
| RViz | `osrf/ros:jazzy-desktop` | `robot-packing:rviz-jazzy` | [rviz/Dockerfile](rviz/Dockerfile) |

Both images include `/workcell/application/launcher/`. Copy the [launcher guide](docs/launcher.md), shell scripts, and checksum file to the host. The robot models and motion data stay in the image.

To rebuild an image, run the corresponding command from the project root.

```bash
ACCEPT_EULA=Y bash install.sh
docker build --network=none -f rviz/Dockerfile -t robot-packing:rviz-jazzy .
```

Before distributing the images, run the modes you plan to share and check that each one finishes.

```bash
ACCEPT_EULA=Y bash run.sh playback --speed 8 --exit-when-finished
ACCEPT_EULA=Y bash run.sh physics --headless
ACCEPT_EULA=Y bash check.sh result
bash run_rviz.sh playback --speed 8 --exit-when-finished
```

Review the redistribution terms for the base images and models, including the [model notices](licenses/README.md) and [NVIDIA’s gripper notice](physics/models/robotiq_gripper/LICENSE.md). The build and launch scripts do not upload images to any registry.

## 4. Use a shared Docker Hub image

Use this section if someone provided a Docker Hub repository and image tag. Replace `account/repository` with that repository name. The example extracts the launcher from the RViz image. For Isaac Sim, set `tag=isaac-sim-6.0.1` instead.

Start in a directory without an existing `robot-packing` folder. The commands [pull the image](https://docs.docker.com/reference/cli/docker/image/pull/), [create a temporary container](https://docs.docker.com/reference/cli/docker/container/create/) without starting it, and [copy out the launcher](https://docs.docker.com/reference/cli/docker/container/cp/). This method works without a separate source checkout.

```bash
(
  set -eu
  repository='account/repository'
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

Once the checksums match, enter the launcher folder.

```bash
cd robot-packing
```

Use the Docker commands in section 2 from this folder. If you switch modes and the required image is missing, the launcher pulls the corresponding tag from the repository saved in `repository.txt`. Once the images are available, the containers run with external networking disabled. The `--installed` option requires the full source package.

## 5. Transfer images to an offline computer

Save one or both installed images. The script stops if a file with the same name already exists.

```bash
bash save_image.sh simulation
bash save_image.sh rviz
```

Transfer the resulting archives, their checksum files, and the source package to the offline computer. From the folder containing the image archive, verify the checksum and load the image. For RViz, replace `simulation` with `rviz` in both filenames.

```bash
sha256sum -c robot_packing_simulation.tar.gz.sha256 &&
docker image load -i robot_packing_simulation.tar.gz
```

Return to the source folder and use the Docker commands in section 2. The exported images exclude display credentials, temporary run directories, and the Docker volume that stores the latest simulation state.

## 6. Troubleshooting

| Symptom | What to check |
| --- | --- |
| An image is missing or the download fails | Run `docker info` and check the repository name, tag, access permissions, network connection, and free disk space. |
| The window does not open | Check `DISPLAY`, `XAUTHORITY`, and `xauth` in your local desktop session. Isaac Sim supports `--headless`. RViz requires a display. |
| A container with the same name is already running | Run `docker ps` to identify the running container and close its window before starting another session. |
| A checksum fails | Extract a fresh copy into an empty folder and run `bash check.sh`. |
| RViz shows an earlier run | Confirm that Isaac Sim has started the task in `physics` mode and that both applications use the same installation method. |

Docker stores the latest physics state and graphics cache in the `robot-packing-state` volume. Local installations use `.runtime` in the source folder by default. If the parent folder contains `.runtime/COLCON_IGNORE`, the launchers use `../.runtime/robot_packing` instead.
