# Change the controller

Edit `control()` in `camslab/camslab/controller.py`. The node calls it at 50 Hz and keeps
the saturation, stale-pose and safe-area checks outside it.

```{literalinclude} ../camslab/camslab/controller.py
:language: python
:start-at: "def control("
```

| Name | Meaning |
|---|---|
| `state.p`, `state.q` | rear-axle position $p$ [m], heading $q = (\cos\theta, \sin\theta)$ |
| `ref.p`, `ref.q`, `ref.v`, `ref.w` | reference position, direction, speed, turning rate |
| `params` | gains and limits (`camslab/camslab/types.py`) |
| return `(v, w)` | speed [m/s], turning rate [rad/s] |

The built-in law, with $S$ the 90 degree rotation:

$$
v = \langle v^* q^* + k_\parallel (p^* - p),\ q \rangle, \qquad
\omega = \omega^* + \langle k_\perp v^* (p^* - p) + k_q q^*,\ S q \rangle
$$

Test without ROS, then restart the simulator:

```bash
cd camslab_standalone
uv run pytest tests/tracking
uv run python -m camslab_standalone.tracking
```

To add a gain `k_i`: add it to `Params` in `types.py`, to `GAIN_FIELDS` in
`controller_node.py` and to `config/params.yaml`.

## Your own node

Press **Stop** in the web UI and run any node that reads `/angostura/pose`
(`geometry_msgs/PoseStamped`, $\theta = 2\,\mathrm{atan2}(z, w)$) and publishes
`/angostura/cmd_vel` (`geometry_msgs/Twist`: `linear.x`, `angular.z`). In Gazebo, pass
`--ros-args -p use_sim_time:=true`. Example: `docs/examples/my_controller.py`.

```{warning}
Your own node has no limits and the car keeps its last command. Limit $|v| \le 0.6$ m/s
and $|\omega| \le \min(2, 2.9|v|)$ rad/s, and publish zero when the pose is older than
0.5 s and before exiting.
```
