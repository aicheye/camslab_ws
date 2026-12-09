# Install

Requires Ubuntu 22.04 and ROS 2 Humble. Use the host install for development, or Docker
to keep ROS and Gazebo in a container.

## Host install

1. Install ROS 2 Humble Desktop ([guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)).
2. Install the build tools:

   ```bash
   sudo apt install python3-colcon-common-extensions python3-rosdep
   sudo rosdep init
   rosdep update
   ```

   Ignore a `rosdep init` error saying it is already initialized.
3. Clone and install dependencies:

   ```bash
   cd ~
   git clone https://github.com/aicheye/camslab_ws.git
   cd camslab_ws
   source /opt/ros/humble/setup.bash
   rosdep install --from-paths . --ignore-src -y
   ```

4. Build, and again after pulling changes:

   ```bash
   colcon build --symlink-install
   ```

```{tip}
Add `source /opt/ros/humble/setup.bash` to `~/.bashrc`. In zsh, source the `setup.zsh`
files; the `.bash` ones fail with `no such file or directory: .../local_setup.sh`.
```

Verify the build:

```bash
source install/setup.bash
ros2 pkg prefix camslab
```

It must print a path containing `install/camslab`.

## Docker

Install Docker and allow your user to run it. From the repository root:

```bash
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm ros
```

In the container:

```bash
colcon build --symlink-install
source install/setup.bash
```

Run the simulator from that shell ({doc}`simulator`). Rebuild the workspace after changing
a `package.xml`, `setup.py` or Python dependency, and the image after changing the
Dockerfile or system dependencies.
