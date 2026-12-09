# Fiducial surveying on a real car

The survey estimates the camera extrinsic `X = R_T_C` of a USB camera on a car and the
pose of every ArUco marker, from the motion capture pose. Only one marker height has to
be known.

```{image} images/survey-system.svg
:alt: The camera node and command relay run on the car; everything else runs on this computer.
:width: 100%
```

The car runs the camera node `camslab/camslab/car_node.py` and, with `drive: true`, the
command relay `camslab/camslab/car_drive.py`, both uploaded over ssh at every start.
Topics are in the namespace `/<name>`.

## Hardware

- A car tracked by the motion capture, rigid body origin at the rear-axle centre, x
  forward, z up (S1 or R2).
- A USB camera fixed anywhere on the car.
- Two or more ArUco markers, `DICT_4X4_50`, side 0.14 m, on the stands of
  `hardware/marker_mounts/` (its README gives the marker heights).

## Setup

The car needs `python3`, `rclpy`, `numpy`, OpenCV with aruco and `aruco_msgs`, which the
R2's `yahboom_robot` container (user `jetson`) has. The cars have no internet; install a
missing ROS package with `ros2 run camslab car install ros-humble-aruco-msgs`.

On this computer:

1. Build the workspace ({doc}`install`) and put these in your shell's startup file:

       export ROS_DOMAIN_ID=32
       source /opt/ros/humble/setup.<shell>
       source <repository>/install/setup.<shell>

2. Set `name`, `camera_host` (`user@address`) and `camera` in `camslab/config/survey.yaml`.
3. Run `ros2 run camslab car setup`, fix every `FAIL` line and repeat. It installs an ssh
   key on the car (asks the password once) and checks the container, modules, camera and
   clock. Run it once per car and computer and after a car's address changes.

| Command (`ros2 run camslab car ...`) | Purpose |
|---|---|
| `clock` | Set the car's clock once. The Jetson drifts about 20 ms in ten minutes and the check fails above 20 ms, so run it after power-up and before each run. |
| `chrony` | Sync the car to this computer's clock permanently (changes `/etc/chrony.conf` and firewalld here; sudo on both sides). Use only on your own computer. |
| `find` | Scan the `/24` of `camera_host` (or `--subnet 192.168.1.0/24`) for cars; prints host key match, login, hostname and Jetson serial. |
| `camera` | Run the camera node alone and print rates and markers every 2 s. |
| `status [--show]` | Show topic rates and markers; `--show` opens the preview. |
| `teleop` | Drive from the keyboard ([Driving by hand](#driving-by-hand)). |
| `drive` | Start the command relay alone. |
| `video` | Copy frame recordings to `surveys/video`. |

## Check the camera in RViz

No motion capture is needed:

    ros2 launch camslab camera_test.launch.py

Hold a marker in front of the camera and check the square RViz draws for it:

1. Ahead is +x, left +y, up +z. At 1 m and 2 m the distance matches a tape measure to a
   few centimetres. A constant-factor error means a wrong `marker_size` or calibration.
2. The square tilts with the marker.
3. The observation rate equals the camera frame rate, and the logged detection time stays
   below the frame period.

A marker labelled `small` or `ambiguous` in red was dropped ([Which images are used](#which-images-are-used)).

## Camera calibration

Calibrations are in `camslab/config/cameras/`, one per camera model and image size, named
`<model>_<width>x<height>`. If the camera is listed, set `camera` and skip to {ref}`settings`.

The lab's board is a 6 x 6 AprilGrid of 36h11 tags, ids 0 to 35, 8.8 cm tags, 2.64 cm
spacing. For another 36h11 grid pass `--cols`, `--rows`, `--tag` and `--spacing` (m).

1. Stop `survey.launch.py`, which holds the camera.
2. Run `ros2 run camslab car calibrate --name yahboom_r2_640x480`.
3. Move the flat board slowly: near and far, in every corner and edge, flat and tilted 20
   to 45 degrees each way. The window's `need:` line shows what is missing. It finishes
   at 20 views or more. Press `c` to calibrate early (5 views minimum) or `q` to quit.
4. Accept a reprojection error below 0.5 px; repeat above 1 px. The report is in
   `~/camslab_calibration/<name>/`.
5. The tool writes `camslab/config/cameras/<name>.yaml` and sets `camera`. Commit the file.

Options: `--no-camera` uses an existing `preview/compressed` or `image_raw/compressed`
stream; `--save views/` keeps frames for `ros2 run camslab calibrate --name <name> --images views/`;
`ros2 run camslab calibrate --device /dev/video0` calibrates a local camera.
`survey.launch.py` refuses a calibration whose size differs from `image_width` and
`image_height`.

Without a calibration, leave `camera` empty and set `nominal_fov` (horizontal degrees, 60
for a typical webcam). All distances then carry a scale error. Remove it afterwards.

(settings)=
## Settings

Per-car and per-session keys in `camslab/config/survey.yaml`:

| Key | Meaning |
|---|---|
| `name` | ROS namespace and rigid body name |
| `camera_host` | car as `user@address`; empty runs the camera node here |
| `camera` | calibration name in `config/cameras/` or a path |
| `mocap_server` | VRPN server; `python3 scripts/find_vicon.py` finds it |
| `camera_delay` | image latency [s], measured by the [batch check](#batch-check) |
| `drive` | `teleop`, `true` (controller drives the bowtie) or `false` (no commands) |
| `driver_cmd_vel` | Twist topic of the car's driver |
| `controller` | `kappa_max`, `v_max`, `w_max` ({doc}`configuration`) and `corner_radius` [m] (0: `1 / kappa_max`) |
| `marker_ids` | markers in the room |
| `marker_height`, `marker_height_known` | centre heights above motion capture z = 0, and which the estimator uses |

Lab-wide defaults are in `DEFAULTS` in `camslab/camslab/car.py`. Override any key in
`survey.yaml` or on any `car` or launch command line as `key:=value`:

| Key | Default | Meaning |
|---|---|---|
| `tracker` | empty | rigid body name if not `name` |
| `mocap_port` | 3883 | VRPN port |
| `container`, `ros_distro` | `yahboom_robot`, `humble` | car's container (empty: host) |
| `video_device`, `image_width`, `image_height`, `framerate`, `pixel_format` | `/dev/video0`, 640, 480, 30, `yuyv` | as `v4l2-ctl --list-formats-ext` lists |
| `nominal_fov` | 0 | field of view without calibration [deg] |
| `preview_rate` | 2 | preview frames per second |
| `record_video` | false | keep every frame on the car |
| `dictionary`, `marker_size` | `DICT_4X4_50`, 0.14 | printed markers; only `marker_ids` are published |
| `min_marker_pixels`, `ambiguity_ratio` | 30, 2 | detection filters; 0 disables |
| `max_yaw_rate` | 0.5 | skip images when turning faster [rad/s] |
| `straight_tol` | 0.01 | translation pair threshold [rad] |
| `marker_position_noise`, `marker_rotation_noise`, `marker_height_noise` | 0.013, 0.7, 0.002 | noise for the covariance radii [m, deg, m] |
| `command_timeout` | 0.5 | relay timeout [s] |
| `rviz`, `webui`, `port` | true, true, 8000 | RViz, web UI and its port |

Estimator gains and pair thresholds are in `config/fiducial.yaml`.

## A survey session

First pass `car setup` and the wheels-off test in [Driving and safety](#driving-and-safety).

1. Define the car in the motion capture as `name`. Switch on the car and its driver, then:

       ros2 run camslab car clock
       ros2 launch camslab survey.launch.py

   Run `ros2 run camslab car status --show` and check: `observations` at the camera rate,
   `camera_info` shows `fx ...` and not `uncalibrated`, `seen` lists markers, `pose` at
   100 Hz and `estimate` arrives.
2. In the web UI, check **edit** in **Safety polytope**, carry the car to each floor
   corner and press **Add robot position**, then **Apply and save** and uncheck **edit**.
   The path becomes the largest bowtie that fits (at most 4 m by 2 m; none fits under
   2.7 m by 1.6 m).
3. Place the car in the middle, pointing along the path, and press **Start** for one lap
   without stands. If it runs wide in corners, raise `corner_radius` (0.5 m; at most
   0.6 m at full size) and relaunch.
4. Put each stand about 0.5 m past a corner, on the line the car drives toward it, facing
   the car. The car drives X, B, D, A, C, X:

       A               B        A, B: the corners where a diagonal ends
       |\             /|
       | \           / |
       v  \         /  v        both short sides are driven this way
       |   \       /   |
       |    \     /    |
       |      X        |        X: the centre, where a lap starts
       |    /     \    |
       |   /       \   |
       C               D        C, D: the corners where a short side ends

   With two stands, put one past A facing D and one past D facing B. At least one must
   be past C or D, or the camera position is not identified. Weight an overhang stand's
   foot with 200 g. Correct `marker_height` if it is off by more than 2 mm.
5. Record, from the repository folder:

       ros2 bag record -o survey_1 /angostura/pose /angostura/observations /angostura/estimate

   Run `car clock` again, press **Start**, drive four laps, press **Stop** and Ctrl-C
   the recording.
6. Run the [batch check](#batch-check).

Every marker must be seen while driving straight toward it, within about 2 m, and one
from two directions at least 30 degrees apart. A marker facing within 40 degrees of the
motion capture +y axis gets a poor orientation estimate.

`/<name>/estimate` holds the camera Cayley vector `x` and position `t_X`, then per marker
three Cayley components and three positions in `marker_ids` order.

### Driving by hand

With `drive: teleop`, place the stands anywhere and run `ros2 run camslab car teleop`.
Keys: `w`/`q`/`e` forward, left, right; `s`/`z`/`c` backward; space stops; `+`/`-` speed;
`[`/`]` curvature; `r` resets the estimator; `x` quits. The safe area still applies.
Drive straight at each marker for a metre or more and curve past it until the web UI's
pair bars are full. Do not drive during `car video`.

`car teleop` records to `surveys/<name>_<date>_<time>` unless given `--no-record`.

To keep every camera frame, launch with `record_video:=true` (2 to 4 MB/s on the car),
then run `ros2 run camslab car video`.

A stand defined as rigid body `marker_<id>`, origin at the marker centre, gives the true
marker position. With `ros2 bag record`, add `/vrpn_mocap/marker_<id>/pose`.

## Driving and safety

With `drive: true` the controller starts disabled and **Start** is refused until a safe
area ({doc}`safety-area`) is set. Start the car's driver yourself. The relay forwards
`/<name>/cmd_vel` to `driver_cmd_vel` at 20 Hz and warns when nothing listens.

| Event | Result |
|---|---|
| **Stop** | controller sends zero |
| Path within `polytope_margin` (0.2 m) of the edge, or car outside | **Start** refused |
| Car leaves the safe area | controller disables and sends zero |
| No pose for `pose_timeout` (0.5 s) | controller sends zero |
| WiFi, computer or controller fails | relay sends zero after `command_timeout` (0.5 s) |

```{warning}
Nothing detects obstacles or people. The car front reaches 0.2 m past the safe area, so
keep its edge 0.5 m from walls. The relay cannot stop the car if it or the driver hangs.
Keep the car within reach.
```

Before the first drive and after a driver change:

1. Put the car on a box, wheels off the floor, start its driver and run
   `ros2 run camslab car drive`.
2. In a second terminal:

       ros2 topic pub -r 20 /<name>/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"

   The wheels turn forward. With `angular: {z: 0.3}` the front wheels must steer left;
   otherwise do not use the controller on this car. If nothing moves and the relay warns,
   `driver_cmd_vel` is wrong.
3. Ctrl-C. The wheels stop within 0.5 s and the relay logs `no command for 0.5 s`.
4. Set the safe area after every motion capture calibration.

## Which images are used

The camera node drops a marker as `small` when its shortest side is under
`min_marker_pixels` (30 px: about 2.4 m head-on), and as `ambiguous` when its two pose
solutions differ by over 5 degrees and their reprojection errors are within
`ambiguity_ratio`. The estimator drops images with no pose at image time minus
`camera_delay` (usually a clock offset), and skips images above `max_yaw_rate`. Keep
`straight_tol` at 0.01 rad; the simulation's 0.0005 rad forms no pairs on hardware.

## On another computer

1. Clone and build the Docker image ({doc}`install`). Offline, move it with
   `docker save camslab-ros:humble | gzip > camslab-ros.tar.gz` and
   `docker load < camslab-ros.tar.gz`.
2. `export ROS_DOMAIN_ID=32` before `docker compose -f docker/compose.yaml run --rm ros`.
3. Run `car setup` and `car clock`; `car chrony` is not needed.
4. Without a display, add `rviz:=false`.

## Rehearsal

Simulate a stand layout with the real camera:

    cd camslab_standalone
    uv run python -m camslab_standalone.fiducial.rehearsal

It prints the pairs per marker and the errors per lap. For another layout, add a `stands` list to `survey.yaml`: per marker the stand,
`x`, `y` [m] from the bowtie centre along and across the long side, and `facing` [deg].

```{image} images/survey-layout.png
:alt: Floor plan of the bowtie with two stands
```

(batch-check)=
## Batch check

Fit a recorded run without ROS:

    cd camslab_standalone
    uv run python -m camslab_standalone.fiducial.recorded <bag directory>

It prints the images used per marker, the fit residuals (use them as
`marker_position_noise` and `marker_rotation_noise`), the batch estimate with its
covariance radii, the online estimate's distance to it (which must end inside the
radius), and the residual for delays within 0.10 s of `camera_delay`. Set `camera_delay`
to the delay with the lowest residual.

## Frames

The camera node rotates OpenCV's optical frame (z forward, x right, y down) by
`OPTICAL_TO_BODY` into the estimator's camera frame (x forward, z up). The
marker frame is OpenCV's: x and y in the marker plane, z out of it.
