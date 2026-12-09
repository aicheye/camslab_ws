# Developer notes

| Directory | Contents |
|---|---|
| `camslab/` | ROS 2 package: control law, paths, estimators, nodes, the `car` tool, launch files, configuration |
| `camslab_webui/` | web UI and safe-area logic |
| `camslab_standalone/` | the same code without ROS (uv project) |
| `hardware/marker_mounts/` | printable marker stands and markers |
| `docker/` | ROS 2 Humble image with the lab drivers |

## Without ROS

From `camslab_standalone/`, run `uv run pytest` for all tests and
`uv run python -m <module>` for an experiment:

| Module | Runs |
|---|---|
| `camslab_standalone.tracking` | tracking with the web UI (`--shape`, `--csv`, `--adaptive path\|fiducial`) |
| `camslab_standalone.fiducial` | the fiducial paper's simulation study |
| `camslab_standalone.fiducial.recorded <bag>` | batch fit of a recorded survey |

## Nodes

Each car runs in namespace `<name>`:

| Node | In | Out |
|---|---|---|
| `controller` | `pose` | `cmd_vel`, `ref_pose`, `ref_path`, `safety_polytope`; service `~/enable` |
| `estimator` (with `adaptive:=path` or `fiducial`) | `pose`, `observations` | `estimate` |

The path estimator (`camslab/camslab/adaptive.py`) fits a circle to the path near the
car. The fiducial estimator (`camslab/camslab/fiducial.py`) implements the ECC 2027 paper
by Choopojcharoen and Fidan; its gains are in `config/fiducial.yaml`. It needs straight
driving to identify the camera orientation.

The web UI talks JSON over a WebSocket at `/ws` (`camslab_webui/camslab_webui/server.py`).

## Build these docs

```bash
uv run --no-project --with-requirements docs/requirements.txt sphinx-build -W docs docs/_build/html
```
