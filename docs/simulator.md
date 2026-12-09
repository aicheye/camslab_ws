# Run the simulator

```bash
source install/setup.bash
ros2 launch camslab gazebo_multi.launch.py
```

This starts one car, RViz, the web UI at <http://127.0.0.1:8000> and the controller. Add
`gui:=true` for the Gazebo window. For a real S1, use `live.launch.py`; it starts disabled,
so check the motion capture pose before pressing **Start**.

```{image} images/webui.png
:alt: The web UI
```

## Web UI

| Control | Effect |
|---|---|
| **Start** / **Stop** | enable or disable the controller |
| **Reset** | stop and clear the plots |
| **Download CSV** | save the last 60 s: `t`, `x`, `y`, heading `qx`, `qy`, commands `v`, `w`, error `dist`, reference `xr`, `yr` |
| **Random** | a random path the car can follow |

The CSV does not record the parameters, so note them separately.

## Paths

Select a shape in the web UI, enter its parameters and press Enter, or set them in
`camslab/config/params.yaml`.

| `shape` | Parameters |
|---|---|
| `circle` (a line when `kappa` is 0) | `x0`, `y0`, `theta0`, `kappa`, `circle_speed` |
| `gerono` (figure eight), `ellipse` | `x0`, `y0`, `theta0`, `a`, `b`, `period`, `phi0` |
| `rectangle` | `x0`, `y0`, `theta0`, `a`, `b`, `period` |
| `bowtie` | as `rectangle`, plus `kappa_max` for the corner arcs |
| `spline` | `control_points`, `period` |

`a` and `b` are half-lengths. The car cannot turn tighter than about 0.34 m; tighter
sections run with a warning and saturated commands.

For a `spline`, check **edit** under **Spline control points**, click to add points (at
least 4), drag to move, Shift-click to remove, then press **Apply**. The web UI forgets
the points on exit, so copy them into `params.yaml` as `control_points: [x1, y1, x2, y2, ...]`.

## Safe area

Check **edit** under **Safety polytope**, click the corners on the map (or press **Add
robot position** with the car at each corner), press **Apply and save** and uncheck
**edit**. The controller then refuses paths within 0.2 m of the edge, refuses to start
outside it, and stops the car if it leaves. It is saved to `camslab/config/polytope.yaml`.

```{warning}
Set the safe area again after every motion capture calibration. The car's front reaches
0.2 m past the edge.
```

## Settings

Launch files read `camslab/config/params.yaml`, then `sim.yaml` or `live.yaml`. A launch
argument overrides a value of the same name. Restart after editing; no rebuild is needed.
Write numbers with a decimal point (`2.0`, not `2`).

| Parameter | Default |
|---|---|
| `k_par`, `k_perp`, `k_q` | 1.0, 4.0, 2.0 |
| `v_max` [m/s], `w_max` [rad/s] | 0.6, 2.0 |
| `kappa_max` [1/m] | 2.9 |
| `pose_timeout` [s], `rate` [Hz] | 0.5, 50.0 |

Change a gain while running with `ros2 param set /angostura/controller k_perp 8.0`. Add
cars under `robots` in `sim.yaml`; they all follow the same path and can collide.

## Problems

| Problem | Fix |
|---|---|
| `Package 'camslab' not found` | Build, then `source install/setup.bash`. |
| Web UI does not load | Wait 20 s and refresh, or change `port` in `sim.yaml`. |
| Car does not move | Press **Start** and read the `not enabled:` message in the terminal. |
| `type` error on startup | A YAML number lacks a decimal point. |
| `polytope turns right` | Delete `config/polytope.yaml` and set the safe area again. |
| No window in Docker | Check `$DISPLAY` and `$XAUTHORITY`, or launch with `gui:=false`. |
