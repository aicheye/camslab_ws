# Paths and settings

## Shapes

| `shape` | Path | Set by |
|---|---|---|
| `circle` | circle, or a line when `kappa` is 0 | `x0`, `y0`, `theta0`, `kappa`, `circle_speed` |
| `gerono` | figure eight | `x0`, `y0`, `theta0`, `a`, `b`, `period`, `phi0` |
| `ellipse` | ellipse | `x0`, `y0`, `theta0`, `a`, `b`, `period`, `phi0` |
| `rectangle` | rectangle | `x0`, `y0`, `theta0`, `a`, `b`, `period` |
| `bowtie` | two triangles meeting at the centre, corners rounded at `kappa_max` | `x0`, `y0`, `theta0`, `a`, `b`, `period`, `kappa_max` |
| `spline` | custom closed curve (see below) | `control_points`, `period` |

In the web UI, select a shape, enter its parameters (or press **Random**) and press
Enter. The path restarts.

`theta0` is the circle's start heading or the direction of side `a`. `a` and `b` are
half-lengths along and across `theta0`. A negative `kappa` turns right.

The car's minimum turning radius is about 0.34 m. A tighter or faster path runs with a
warning, but the car cannot follow those sections. The error
jumps at each rectangle corner.

The bow tie has corners at (±`a`, ±`b`), visited in the order (−a, −b), (a, b), (a, −b),
(−a, b). Each corner is an arc of radius 1 / `kappa_max`. With the default `kappa_max`
and `a` = 2 m, `b` must be at least about 0.6 m; the sim rejects a bow tie whose arcs do
not fit.

## Settings

Edit `camslab/config/params.yaml` and restart the simulator; no rebuild is needed. See
{doc}`configuration` for every parameter. To change a value while the simulator runs:

```bash
ros2 param set /angostura/controller k_perp 8.0
```

## Draw a custom path (spline)

The `spline` shape is a closed cubic B-spline. It does not pass through the control
points but stays inside their convex hull. Closer points make tighter turns.

```{image} images/spline.png
:alt: Editing spline control points in the web UI
```

1. Select `spline` and check **edit** in the **Spline control points** box.
2. Click the map to add a point, drag to move one, Shift-click to remove one. Add at
   least 4 points.
3. Press **Apply**, then uncheck **edit**.

The web UI does not keep control points after the simulator stops. Save them in
`params.yaml` as a flat list of `x, y` pairs:

```yaml
control_points: [1.0, 0.8, 2.5, 1.2, 4.0, 0.8, 4.4, 2.5, 2.5, 3.2, 0.6, 2.5]
```
