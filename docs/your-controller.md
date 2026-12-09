# Modify the controller

Edit `control()` in `camslab/camslab/controller.py`. For extra sensors or a separate
process, write a {doc}`custom-node` instead.

## Controller interface

The controller node calls this at 50 Hz:

```{literalinclude} ../camslab/camslab/controller.py
:language: python
:start-at: "def control("
```

| Name | Meaning |
|---|---|
| `state.p`, `state.q` | rear-axle centre $p$ [m], heading $q = (\cos\theta, \sin\theta)$ |
| `ref.p`, `ref.q` | reference position $p^*$ [m] and direction $q^*$ |
| `ref.v`, `ref.w`, `ref.kappa` | path speed $v^*$, turning rate $\omega^*$, curvature $\kappa^*$ |
| `params.k_par`, `k_perp`, `k_q` | gains $k_\parallel, k_\perp, k_q$ |
| return `(v, w)` | speed $v$ [m/s], turning rate $\omega$ [rad/s] |

Vectors are NumPy arrays of shape `(2,)`. `Params` also holds `v_max`, `w_max`,
`kappa_max` and the path parameters (`camslab/camslab/types.py`). With $e = p^* - p$ and
$S = [[0, -1], [1, 0]]$, the longitudinal error is `e @ q` and the lateral error is
`e @ (S @ q)`.

## Build and test

1. Test without ROS, from `camslab_standalone/`:

   ```bash
   uv run pytest tests/tracking
   uv run python -m camslab_standalone.tracking
   ```

2. Restart the simulator ({doc}`running`) without rebuilding, press **Reset** and
   **Start**, and check the tracking-error plot.

Restore it with `git checkout camslab/camslab/controller.py`.

## Add a parameter

For a gain `k_i`:

1. Add `k_i: float = 0.5` to `Params` in `camslab/camslab/types.py`.
2. Add `"k_i"` to `GAIN_FIELDS` in `camslab/camslab/controller_node.py`.
3. Add `k_i: 0.5` to `camslab/config/params.yaml`.
4. Optionally add `"k_i"` to `PARAM_NAMES` in
   `camslab_webui/camslab_webui/webui_bridge.py` for the web UI.

Use `params.k_i` in `control()`, or set it with `ros2 param set /angostura/controller k_i 1.0`.

## Safety rules

- Saturate $|v| \le$ `v_max` and $|\omega| \le \min($`w_max`$, \kappa_{max}|v|)$.
- Reject `NaN` and infinite commands.
- Stop on a pose older than 0.5 s or outside the safe area.
- Reset state, such as an integral, on restart.
