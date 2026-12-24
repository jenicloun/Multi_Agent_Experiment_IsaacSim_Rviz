# How the robots pack and deliver the boxes

Three robots share a corridor and three worktables. They sort six items into two boxes, place both boxes on Table 3, and retract their arms.

## Robot roles

| Robot | Task | Route |
| --- | --- | --- |
| Husky with a Panda arm | Bring two rolls of yellow tape to Table 1, one at a time, then deliver Box 1. | Table 2 → 1 → 2 → 1 → 3 |
| Jackal with two Piper arms | Hand off the screwdriver and camera model simultaneously, then carry Box 2 with both arms. | Table 3 → 1 → 3 |
| UR5e with a Robotiq gripper | Pack the two items already on Table 1 and the four items delivered by the mobile robots. | Fixed at Table 1 |

**Box 1** holds a small box, the screwdriver, and the camera model. **Box 2** holds one roll of brown tape and two rolls of yellow tape. In the code, `camera` refers to the camera model being packed.

## How the simulation works

### 1. Load the workspace and initial poses

Each run starts with the same robot and object poses. The file `physics/workcell/map.json` identifies the corridor map and its boundaries. Coordinates use the `map` frame, with distances in meters. The simulator reads the tabletop and support dimensions from `layout.yaml` and the initial poses from `starting_positions.json` in the same directory.

| Table | Center (x, y) | Tabletop height |
| --- | --- | --- |
| Table 1 | 1.740 m, 0.504 m | 0.741 m |
| Table 2 | 4.735 m, 0.509 m | 0.741 m |
| Table 3 | 7.730 m, 0.627 m | 0.725 m |

Run `bash check.sh` to check the file hashes. With Python 3 available, it also checks initial object positions and the order of the moving parts.

### 2. Coordinate travel through the corridor

Multi-agent pathfinding (MAPF) coordinates where and when each mobile robot moves to prevent collisions in the corridor. The simulation uses the routes in `approved_routes.json`. It checks the space each robot needs as it moves, including its base, arms, and payload.

Husky travels four route segments and Jackal travels two. The planner updates reservations when segments overlap, so a single trip can involve more than one reservation.

The module `physics/packing/swept_execution.py` authorizes movement, and `physics/planning/follower.py` controls the wheels. The robots follow the saved routes while the simulation checks range sensor readings, wheel states, and arrival at each table.

### 3. Control the arms and grippers

The physics engine advances in steps of 1/60 second. The file `physics/workcell/control_schedule.json` specifies joint targets, command times, and the times when the robots may start moving. The controller in `physics/planning/control_clock.py` checks joint feedback and command order before sending each target.

The schedule contains 268 arm commands and 7 route reservations. The Panda arm receives 46 commands, the two Piper arms receive 34 each, and the UR5e receives 154.

The task controller in `physics/packing/packing_task.py` checks that the handoff area is clear, the sorting arm has withdrawn, and the boxes are ready. The grasping logic in `grasp.py` uses simulated object poses and contact data. Once the gripper makes contact, a temporary attachment helps hold the object. The simulation also secures items inside each box during transport.

### 4. Hand off, sort, and deliver the items

| Stage | What to watch for |
| --- | --- |
| Initial sorting | The UR5e places the small box in Box 1 and the brown tape in Box 2. |
| Panda handoff | Panda delivers the first roll of yellow tape. The UR5e puts it in Box 2. |
| Piper handoff | The two Piper arms release the screwdriver and camera model at the same time. |
| Finish packing Box 1 | The UR5e places the screwdriver in Box 1 and stacks the camera model on top. |
| First pickup | Panda hands off the second roll of yellow tape, then lifts Box 1 for delivery. |
| Finish packing Box 2 | The UR5e stacks the last roll of tape. Both Piper arms lift Box 2. |
| Delivery | The mobile robots place the boxes side by side on Table 3 and retract their arms. |

### 5. Check the result

The module `physics/planning/runtime.py` checks the final location of each item, simultaneous release by the Piper arms, the carrier assigned to each box, and arm retraction after release. It also checks for unsafe contacts and any objects still attached to grippers. The run reaches `DONE` after these checks pass. See [Checking results](verification/README.md) for the command that matches your setup.

## Playback and physics modes

| Stage | Recorded playback | Physics simulation |
| --- | --- | --- |
| Input | `playback/workcell_scene.usdc` provides the scene. `robot_motion.bin` stores positions and orientations. | `physics/models` provides the robots. `physics/workcell` provides the map, layout, routes, and control inputs. |
| Timing | `task_timeline.json` maps playback time to the recorded samples. | `physics/planning/simulation.py` computes motion and contacts at 60 steps per simulated second. |
| Display | `playback/replay.py` updates the poses of 57 parts and objects. | `physics/packing/live_state.py` shares the latest simulated state with RViz. |
| Completion | The player checks the scene poses and final sorting state. | The task controller checks the events and results of the current run. |

Both modes use the Isaac Sim window configured in `desktop.py`. The default view shows the corridor and all three tables. The GIFs in the README show selected parts of the task.

## What RViz displays

In standalone playback, RViz reads the recorded motion. In live mode, it reads the latest `current_state.json`. The simulation replaces the file in a single operation so RViz always reads a complete update.

The display publishes visualization markers on three ROS 2 topics, `/packing/parts`, `/packing/routes`, and `/packing/walls`. It sends no control commands. Docker disables external networking during the run, and ROS 2 Jazzy discovery is limited to the local machine. The package contains no drivers or connection settings for physical robots.

[Quick start](README.md) · [File guide](FILES.md) · [Checking results](verification/README.md)
