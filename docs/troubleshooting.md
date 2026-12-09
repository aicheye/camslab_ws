# Troubleshooting

Check the build first:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg prefix camslab
```

If it fails, see {doc}`install`.

| Problem | Solution |
|---|---|
| `Package 'camslab' not found` | Source `install/setup.bash`, or build first. |
| Web UI does not load | Wait about 20 s after launching, then refresh. |
| Car does not move | Press **Start**, then read the terminal's `not enabled:` message. |
| "kappa_max" or "w_max" warning | Make the path bigger or slower. |
| "... is not implemented" | Use `circle`. |
| "type" error on startup | A YAML number lacks a decimal point. Use `2.0`, not `2`. |
| Path rejected with "safety polytope" | Move the path inward or make it smaller. |
| "left the safety polytope, disabling" | Move the car back inside and press **Start**. |
| `polytope turns right` | `camslab/config/polytope.yaml` is not convex. Delete it and set the safe area again. |
| `Address already in use` or port 8000 error | Stop the other web UI or set another `port`. |
| Gazebo or RViz does not open in Docker | Start the container from a graphical session and check `$DISPLAY` and `$XAUTHORITY`, or set `gui: false`. |
| `rosdep` cannot resolve a dependency | Source ROS, run `rosdep update` and repeat `rosdep install --from-paths . --ignore-src -y`. |
