# Check the files and the latest physics result

Run these commands from the project root. See the [quick start](../README.md) for launch commands and the [installation guide](../INSTALL.md) for troubleshooting.

## Check the files before running

```bash
bash check.sh
```

This check works offline without a GPU. It computes each file’s SHA-256 checksum and compares it with the value in the corresponding manifest.

| Manifest | Files covered |
| --- | --- |
| `verification/installer.sha256` | Documentation, launch scripts, Dockerfiles, and the other two manifests |
| `verification/files.sha256` | Map, robot models, playback data, and physics simulation code |
| `rviz/files.sha256` | RViz meshes, display settings, visualization code, and shared playback data |

If Python 3 is available, the [package checker](check_package.py) reads the [reference values](reference.json) and checks the map, initial poses, routes, command sequence, and playback data. The [RViz mesh checker](../rviz/parts.py) checks the geometry files and their mapping to robot parts.

If you copied only the launcher folder from a Docker image, `bash check.sh` uses `launcher.sha256` to verify the files in that folder.

## Check a completed physics run

Choose the command that matches how you started `physics`. Set `ACCEPT_EULA=Y` only if you accept the NVIDIA license terms.

| How you ran Isaac Sim | Command | Result file |
| --- | --- | --- |
| Docker | `ACCEPT_EULA=Y bash check.sh result` | `current_state.json` in the `robot-packing-state` volume |
| Local installation | `bash check.sh installed` | `.runtime/state/current_state.json` by default |

A run progresses through `STARTING`, `ACTIVE`, and `VERIFYING`. The final state is `DONE` on success or `FAILED` if the simulation stops with an error.

The checker verifies the contents and destination of each box, the joint commands, the route reservations, and the order in which the robots released the boxes and retracted their arms. It reports the largest differences in final position and orientation in millimeters and degrees.

- **Missing result** — Run `physics` to completion. A `playback` session does not produce a new physics result.
- **File error** — Check the first filename in the error message, extract a fresh copy of the package into an empty folder, and run `bash check.sh` again.
- **`FAILED`** — Start with the first error in the Isaac Sim terminal.
