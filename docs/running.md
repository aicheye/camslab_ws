# Run the simulator

## Start and stop

From the repository root:

```bash
source install/setup.bash
ros2 launch camslab gazebo_multi.launch.py
```

This starts one robot, RViz, the web UI and an enabled controller. After about 20 s the
car follows the default path. Open <http://127.0.0.1:8000>. Stop with `Ctrl + C`.

Add `gui:=true` for the Gazebo window. For other settings see {doc}`configuration`.

In RViz the orange line is the path, the orange arrow is the reference point $p^*$ and a
red outline is the safe area.

```{image} images/rviz.png
:alt: RViz showing the car on a circular path
```

## Web UI

```{image} images/webui.png
:alt: The web UI
```

- **Start** / **Stop**: enable or disable the controller.
- **Reset**: stop and clear the plots.
- **Download CSV**: save the logged run.
- **Fit** / **Reset view**: fit the map to the path, or reset the zoom.
- **Random**: generate a random path the car can follow.

The map origin (0, 0) is bottom left. Errors and warnings appear at the top. If the page
does not load, wait for the web server, or change `port` in `config/sim.yaml` if port
8000 is in use.

## Record a run

1. Press **Reset**, set the path ({doc}`paths`) and press **Start**.
2. Press **Stop**, then **Download CSV**. Up to 60 s is logged.
3. Rename the file, for example `circle_kperp4_trial1.csv`. Note the parameters
   separately; the CSV does not contain them.

| CSV column | Meaning |
|---|---|
| `t` | time since Start [s] |
| `x`, `y` | position $p$ [m] |
| `qx`, `qy` | heading unit vector, angle `atan2(qy, qx)` |
| `v`, `w` | commanded speed [m/s], turning rate [rad/s] |
| `dist` | tracking error $\lVert p^* - p \rVert$ [m] |
| `xr`, `yr` | reference $p^*$ [m] |
