# Write a custom controller node

A custom ROS 2 node computes its own reference and command.

| Topic | Type | Direction | Contents |
|---|---|---|---|
| `/angostura/pose` | `geometry_msgs/PoseStamped` | in, 100 Hz | `pose.position`; $\theta = 2\,\mathrm{atan2}(z, w)$ of `pose.orientation` |
| `/angostura/cmd_vel` | `geometry_msgs/Twist` | out | $v$ in `linear.x`, $\omega$ in `angular.z` |

## Run the node

1. Start the simulator ({doc}`running`).
2. Press **Stop**. The built-in controller publishes zero for 1 s, then stops.
3. In another terminal:

   ```bash
   source ~/camslab_ws/install/setup.bash
   python3 my_controller.py --ros-args -p use_sim_time:=true
   ```

4. Stop it with `Ctrl + C`.

## Python example

Tracks a 1 m circle:

```{literalinclude} examples/my_controller.py
:language: python
```

## MATLAB example

```matlab
node = ros2node("/my_controller");
poseSub = ros2subscriber(node, "/angostura/pose", "geometry_msgs/PoseStamped");
cmdPub = ros2publisher(node, "/angostura/cmd_vel", "geometry_msgs/Twist");
cmd = ros2message(cmdPub);

rate = ros2rate(node, 50);
for k = 1:3000                      % 60 s at 50 Hz
    msg = poseSub.LatestMessage;
    if isempty(msg), waitfor(rate); continue, end
    p = [msg.pose.position.x; msg.pose.position.y];
    theta = 2 * atan2(msg.pose.orientation.z, msg.pose.orientation.w);
    % ... compute v and w from p and theta ...
    cmd.linear.x = v;
    cmd.angular.z = w;
    send(cmdPub, cmd);
    waitfor(rate);
end
cmd.linear.x = 0; cmd.angular.z = 0; send(cmdPub, cmd);
```

## Safety

A custom node has no built-in saturation or safe-area checks, and the car keeps its last
command. Before using a real car:

- Saturate $|v| \le 0.6$ m/s and $|\omega| \le \min(2, 2.9 |v|)$ rad/s.
- Publish zero when the pose is older than 0.5 s, and before exiting.
- Publish at a fixed rate (the built-in controller uses 50 Hz).

To compare controllers, use the same path, start pose and duration and compare `dist`
in each CSV.
