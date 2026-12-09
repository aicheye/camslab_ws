# Configuration reference

Launch files load `camslab/config/params.yaml` (shared trajectory, gains and limits),
then `sim.yaml` or `live.yaml` (launch settings and a `controller:` block), then the
`polytope:=` file. A launch argument overrides a top-level value of the same name. Restart
after editing; no rebuild is needed. To use a copy:

```bash
ros2 launch camslab gazebo_multi.launch.py config:=/path/to/sim.yaml
```

## Shared parameters (`params.yaml`)

Write numbers with a decimal point (`2.0`, not `2`). See {doc}`paths` for shapes.

| Parameter | Meaning | Default |
|---|---|---|
| `shape` | path shape | `circle` |
| `x0`, `y0` | circle start or shape centre [m] | `2.0`, `1.0` |
| `theta0` | circle heading or shape axis [rad] | `0.0` |
| `circle_speed` | [m/s] | `0.3` |
| `kappa` | circle curvature [1/m]; 0 is a line | `1.0` |
| `a`, `b` | half-axes or half-sides [m] | `2.0`, `1.0` |
| `period`, `phi0` | lap time [s], start phase [rad] | `40.0`, `0.0` |
| `control_points` | flat spline list, 4 points minimum | see YAML |
| `t_max` | duration of drawn path and checks [s] | `60.0` |
| `k_par`, `k_perp`, `k_q` | gains | `1.0`, `4.0`, `2.0` |
| `v_max`, `w_max` | limits [m/s], [rad/s] | `0.6`, `2.0` |
| `pose_timeout`, `rate` | [s], [Hz] | `0.5`, `50.0` |

A trajectory change restarts the reference clock. A path beyond `kappa_max` or `w_max`
is accepted with a warning and the commands stay saturated.

## Gazebo (`sim.yaml`)

- `gui: false`, `rviz: true`, `webui: true`: which windows open.
- `port: 8000`: web UI port.
- `start_enabled: true`: enable after a fresh pose.
- `controller.kappa_max: 2.9`: curvature limit [1/m].
- `robots`: entries with `name`, `x`, `y`, optional `yaw` and `color`. The web UI plots
  the first robot. All robots follow the same reference.

## Real S1 (`live.yaml`)

- `name: angostura`: namespace and TF prefix.
- `serial_number`, `mocap_server`, `mocap_port`: lab-specific S1 serial and VRPN server.
- `conn_type: sta`: `sta`, `ap` or `rndis`.
- `chassis_timeout: 0.5`: stale-command timeout [s].
- `tracker`: rigid body name; empty uses `name`.
- `start_enabled: false`: keep it, and check the mocap pose before pressing **Start**.
- `controller.kappa_max: 2.9`: curvature limit [1/m].

## Safety polytope file

Saved to `config/polytope.yaml`; override with `polytope:=/path/to/polytope.yaml`.
Map-frame, counter-clockwise, convex:

```yaml
/**/controller:
  ros__parameters:
    polytope: [x1, y1, x2, y2, ...]
    polytope_margin: 0.2
```

Clearing the polygon in the web UI deletes the file. Reset it after each mocap calibration.
