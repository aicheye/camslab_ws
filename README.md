# camslab_ws

Trajectory tracking for the lab's Yahboom ROSMASTER R2 cars and DJI RoboMaster S1, and
ArUco fiducial surveying from a camera on a car.

Documentation: <https://camslab-ws.readthedocs.io/>

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch camslab gazebo_multi.launch.py   # then open http://127.0.0.1:8000
```

| Mode | Command |
|---|---|
| Python only, no ROS | `cd camslab_standalone && uv run python -m camslab_standalone.tracking` |
| Gazebo and RViz | `ros2 launch camslab gazebo_multi.launch.py` |
| Real S1 | `ros2 launch camslab live.launch.py` |
| Fiducial survey | `ros2 launch camslab survey.launch.py` |
