# camslab_ws

Trajectory-tracking experiments for the lab's Yahboom ROSMASTER R2 cars and DJI
RoboMaster S1, and ArUco fiducial surveying from a camera on a car. Documentation starts
at [docs/index.md](docs/index.md).

## Quick start

After installing ROS 2 Humble and the workspace ([Install](docs/install.md)):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch camslab gazebo_multi.launch.py
```

Open <http://127.0.0.1:8000> and press **Start**.

## Modes

| Mode | Command |
|---|---|
| Standalone Python, no ROS | `cd camslab_standalone && uv run python -m camslab_standalone.tracking` |
| Gazebo and RViz | `ros2 launch camslab gazebo_multi.launch.py` |
| Real S1 | `ros2 launch camslab live.launch.py` |
| Fiducial survey ([guide](docs/hardware-survey.md)) | `ros2 launch camslab survey.launch.py` |

The real-robot launch starts disabled. Check the mocap pose before pressing **Start**.

## Build the documentation

```bash
uv run --no-project --with-requirements docs/requirements.txt \
  sphinx-build -W docs docs/_build/html
```

## Layout

| Directory | Contents |
|---|---|
| `camslab/` | ROS 2 nodes, control law, trajectories, estimators, Gazebo model, launch files, configuration |
| `camslab_webui/` | web UI |
| `camslab_standalone/` | experiments without ROS |
| `hardware/` | printable marker stands and markers |
| `docker/` | ROS 2 Humble image with the lab drivers |
| `docs/` | documentation |
