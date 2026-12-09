# Developer reference

For the normal workflow see {doc}`install` and {doc}`running`.

## Package layout

| Directory | Contents |
|---|---|
| `camslab/` | ROS 2 package: library, nodes, the `car` and `calibrate` tools, launch files, Gazebo model, RViz config, camera calibrations in `config/cameras/` |
| `camslab_webui/` | web UI and safety-polytope logic |
| `camslab_standalone/` | experiments without ROS; `common/unicycle.py` has the plant and command clamp |
| `hardware/` | `marker_mounts/`: fiducial stands and printable markers |
| `docker/` | ROS 2 Humble image with the lab drivers ({doc}`install`) |

`camslab_standalone/` has `COLCON_IGNORE`. It is a uv project that imports `camslab` and
`camslab_webui` from the repository. From `camslab_standalone/`, run an experiment with
`uv run python -m <module>` and all tests with `uv run pytest`:

| Experiment | Module | Tests |
|---|---|---|
| Tracking with the web UI | `camslab_standalone.tracking` | `tests/tracking` |
| Mass-spring-damper estimation | `camslab_standalone.msd` | `tests/msd` |
| Circular path identification | `camslab_standalone.path_circle` | `tests/path_circle` |
| Fiducial surveying study | `camslab_standalone.fiducial` | `tests/fiducial` |
| Hardware survey rehearsal | `camslab_standalone.fiducial.rehearsal` | `tests/fiducial/test_rehearsal.py` |
| Batch check of a recorded rosbag2 | `camslab_standalone.fiducial.recorded <bag>` | `tests/fiducial/test_recorded.py` |

## Standalone simulator

Options of `camslab_standalone.tracking`:

| Option | Effect |
|---|---|
| `--shape gerono`, `--csv run.csv` | choose the shape, write a CSV |
| `--initial X Y THETA_DEG`, `--seed N` | repeatable start |
| `--dt` | step size, default 0.005 s; `--dt 0.02` matches the 50 Hz ROS controller |
| `--adaptive path` or `--adaptive fiducial` | run an estimator next to the controller |

## Gazebo nodes and topics

`gazebo_multi.launch.py` starts Gazebo, a clock bridge, one `robot.launch.py` group per
fleet entry, RViz and the web UI. Each robot runs in namespace `<name>`:

| Node | Subscribes | Publishes |
|---|---|---|
| `controller` | `pose` | `cmd_vel`, `ref_pose`, `ref_path`, `safety_polytope` |
| `parameter_bridge` | Gazebo pose, joint states, `cmd_vel` | `pose`, `joint_states`, Gazebo `cmd_vel` |
| `robot_state_publisher` | `joint_states`, robot xacro | robot TF |
| `pose_tf` | `pose` | `map` to `base_footprint` TF |

The controller exposes `~/enable` (`std_srvs/srv/SetBool`). Gazebo nodes use
`use_sim_time`. The tracked point `base_footprint` is the rear-axle centre.

## Adaptive estimators

The estimator only observes; it does not change the commands.

| Kind | Module | Estimates |
|---|---|---|
| `path` | `camslab/camslab/adaptive.py` | circle `[r, c_x, c_y]` fitting the path near the robot |
| `fiducial` | `camslab/camslab/fiducial.py` | camera extrinsic `(x, t_X)` and every marker pose `(m_j, t_j)` |

Enable it in Gazebo with `adaptive:=path` or `adaptive:=fiducial`, or `adaptive:` in
`config/sim.yaml`. Each robot then runs `estimator` (`camslab/camslab/estimator_node.py`),
which subscribes to `pose` and publishes `estimate` (`std_msgs/Float64MultiArray`). The
web UI resets it on **Start**.

### Path estimator

| Name | Purpose |
|---|---|
| `Estimator.dynamics(X, p, xi)` | `dX/dt` of the filters and gradient law |
| `Estimator.update(p, xi, dt)` | integrates `dynamics()` over one tick with `solve_ivp` |
| `Estimator.estimate()` | `theta_hat` in `FIELDS` order |
| `Path.xi(p)` | signed distance to the path, positive outside |
| `Path.truth(p)` | osculating circle at the closest path point, for plots; NaN on straight parts |

On the circle shape the radius is not identified, because tracking keeps `xi` near zero.

### Fiducial surveying estimator

`camslab.fiducial` implements the ECC 2027 paper by Choopojcharoen and Fidan. The
derivation is in `docs/fiducial-hints.md` (not built into the site).

| Name | Purpose |
|---|---|
| `Scene` | truth: camera, markers, `fov`, `range`; `observe(W_T_R)` returns each visible `C_T_Mj` |
| `Estimator(n_markers, heights)` | `update(W_T_R, observations, dt)` |
| `Estimator.estimate()` | `[x, t_X, m_1 .. m_N, t_1 .. t_N]` in `fields(N)` order |
| `Estimator.ready()` | whether the orientation and translation laws run |
| `columns(N)` | estimates, true values, then error norms `e_x`, `e_tX`, `e_m`, `e_t` |

The Gazebo scene, gains and pair thresholds are in `camslab/config/fiducial.yaml`. In
Gazebo the node also publishes `fiducials` (`visualization_msgs/MarkerArray`) for RViz.
Rotation pairs need a relative rotation between `psi_min` and `psi_max` (30 and 150
degrees).

The camera orientation needs straight segments (Gerono, or a spline with collinear
control points). On a circle or ellipse `x` stays at its initial value.

| Command | Purpose |
|---|---|
| `python -m camslab_standalone.fiducial` | paper's simulation study; `--runs N` adds noise and reports RMS error against the covariance radius; `--out fig.png` saves the figure |
| `python -m camslab_standalone.fiducial.offline` | batch fit of the web UI's trajectory against the online error |

On a real car the sensor is `car_node.py`; the estimator node uses `sensor: aruco`, pairs
observations with the interpolated mocap pose (`camslab.aruco.PoseHistory`) and publishes
NaN errors. See {doc}`hardware-survey`.

## Fleet

Add robots to `config/sim.yaml` with unique lowercase names. All robots get the same
reference and can collide. The launch file sets
`IGN_PARTITION=camslab_<ROS_DOMAIN_ID>` unless it is already set.

## Safety polytope

`camslab_webui/polytope.py` computes the convex hull and writes the parameter file.
`camslab/camslab/safety.py` does the checks. The polygon has no robot-size margin; leave
clearance for the car body.

## Web UI protocol

JSON over WebSocket at `/ws`, in `camslab_webui/camslab_webui/server.py`:

| Direction | Messages |
|---|---|
| server to UI | `hello`, `config`, `samples`, `fleet`, `status` |
| UI to server | `set_initial`, `set_params`, `randomize_trajectory`, `set_polytope`, `start`, `stop`, `reset` |

Samples stream at 25 Hz.

## Add a controller feature

1. Change the type in `camslab/camslab/types.py`.
2. Add parameters or subscriptions in `camslab/camslab/controller_node.py`.
3. Keep saturation, stale-pose and polytope checks outside the control law.
4. Add tests and run `uv run pytest` in `camslab_standalone/`.
