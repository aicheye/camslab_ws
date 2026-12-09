# Fiducial survey on a real car

Estimates the pose of a USB camera on a car and the pose of every ArUco marker in the
room, from the car's motion capture pose. You drive the car by hand past the markers.

```{image} images/survey-system.svg
:alt: The camera node and command relay run on the car; everything else runs on this computer.
:width: 100%
```

## You need

- A car tracked by the motion capture, rigid body origin at the rear-axle centre, x
  forward, z up. It needs `python3`, `rclpy`, OpenCV with aruco and `aruco_msgs`, which
  the R2's `yahboom_robot` container has.
- A USB camera fixed to the car.
- Two or more `DICT_4X4_50` markers, 0.14 m, on the stands in `hardware/marker_mounts/`.

## Setup, once per car

1. Build the workspace ({doc}`install`) and add to your shell's startup file:

       export ROS_DOMAIN_ID=32
       source /opt/ros/humble/setup.<shell>
       source <repository>/install/setup.<shell>

2. In `camslab/config/survey.yaml`, set `name` (namespace and rigid body), `camera_host`
   (`user@address`), `camera` (a file in `config/cameras/`), `marker_ids` and
   `marker_height` (marker centre above motion capture z = 0).
3. Run `ros2 run camslab car setup`, fix each `FAIL` line and repeat until none is left.
4. Check the drive relay with the wheels off the floor: run `ros2 run camslab car drive`
   and, in another terminal,
   `ros2 topic pub -r 20 /<name>/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`.
   The wheels turn forward. After Ctrl-C they stop within 0.5 s.

If the camera has no calibration in `config/cameras/`, run
`ros2 run camslab car calibrate --name <model>_640x480` with the Robohub AprilGrid board,
move the board around the whole image, near and far, flat and tilted, and accept a
reprojection error below 0.5 px. Commit the file it writes.

## A survey

1. Switch on the car and its driver, then:

       ros2 run camslab car clock
       ros2 launch camslab survey.launch.py

   `ros2 run camslab car status --show` must show observations at the camera rate, a
   calibrated `camera_info`, markers under `seen`, and `pose` at 100 Hz.
2. Set the safe area in the web UI ({doc}`simulator`). Without one the car will not move.
3. Place the stands. Measure each marker height and correct `marker_height` if it is off
   by more than 2 mm.
4. Run `ros2 run camslab car teleop` and drive. The car moves only while a key is held:
   `w`/`q`/`e` forward, left, right; `s`/`z`/`c` back; space stops; `+`/`-` speed; `r`
   resets the estimator; `x` quits.
5. Drive straight at each marker from within 2 m, and past it from two directions at
   least 30 degrees apart, until the web UI's pair bars for every marker are full.

`car teleop` records the run to `surveys/<name>_<date>_<time>`. For the true marker
positions, define each stand as a motion capture rigid body `marker_<id>` with its origin
at the marker centre.

```{warning}
Nothing detects obstacles or people. Keep the safe area 0.5 m from walls and the car
within reach. If the network drops, the relay on the car stops it after 0.5 s.
```

## Check a recording

```bash
cd camslab_standalone
uv run python -m camslab_standalone.fiducial.recorded ../surveys/<run>
```

It prints the images used per marker, the batch estimate with its uncertainty, and the
fit residual for camera delays around `camera_delay`. Set `camera_delay` in
`survey.yaml` to the delay with the lowest residual.

## Problems

| Symptom | Cause |
|---|---|
| Marker shown as `small` | under 30 px wide, about 2.4 m away head-on. Drive closer. |
| Marker shown as `ambiguous` | its pose has two solutions. View it less head-on. |
| No pairs form | turning too fast (`max_yaw_rate` 0.5 rad/s) or `straight_tol` changed from 0.01. |
| Images dropped for missing pose | clock offset. Run `car clock` again. |
| Poor marker orientation | marker faces within 40 degrees of the motion capture +y axis. |

Lab-wide defaults (camera format, marker size, detection limits) are in `DEFAULTS` in
`camslab/camslab/car.py`. Any key can be overridden in `survey.yaml` or on the command
line as `key:=value`.
