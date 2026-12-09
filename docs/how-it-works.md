# How it works

## System overview

```text
Gazebo / mocap
      │ pose
      ▼
  controller ───────────────► cmd_vel ───────────────► robot
      │
      ├── ref_path ──────────► RViz and web UI
      ├── ref_pose ──────────► RViz and web UI
      └── safety_polytope ───► RViz and web UI
```

The standalone simulator uses the same reference and control law without ROS.

## Car model

The controller tracks the rear-axle centre, a unicycle:

$$
\dot p = v\, q, \qquad \dot q = \omega\, S q, \qquad S = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}
$$

with position $p$, heading unit vector $q$, speed $v$ and turning rate $\omega$. With a 0.6 rad steering limit and a 0.235 m wheelbase,

$$
|\omega| \le \kappa_{\max} |v|, \qquad \kappa_{\max} = \frac{\tan 0.6}{0.235} \approx 2.9\ \text{m}^{-1}
$$

## Control law

$$
v = \langle v^* q^* + k_\parallel (p^* - p),\ q \rangle
$$

$$
\omega = \omega^* + \langle k_\perp v^* (p^* - p) + k_q q^*,\ S q \rangle
$$

Starred quantities come from the reference; the gains `k_par`, `k_perp`, `k_q` are positive. Commands are saturated to

$$
|v| \le v_{\max}, \qquad |\omega| \le \min(\omega_{\max},\ \kappa_{\max} |v|)
$$

The controller runs at 50 Hz and commands zero after 0.5 s without a pose.

The control law is in `camslab/camslab/controller.py` and the path shapes in
`camslab/camslab/trajectory.py`. Settings are in {doc}`configuration`.
