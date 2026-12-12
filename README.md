# stretch_cbf_control

ROS 2 packages for end-effector (EE) velocity control of the Hello Robot Stretch, with a control barrier function (CBF) safety filter that keeps the gripper inside a configurable workspace.

Send EE velocities from a keyboard, script, or learned policy. The filter limits them near the workspace boundary, and the controller converts them to base, lift, and arm velocities. A kinematic simulator is included, so everything except the camera can be tried without a robot.

## How it works

```
keyboard_teleop / policy                                      (laptop)
        |  /velocity_pub/vel_command      RelativeMove
        v
   cbf_filter      workspace limits, plane hold, homing       (laptop)
        |  /ee_velocity/ee_cmd_vel        TwistStamped
        |  /ee_velocity/gripper_dir       Int8  (or gripper_cmd, Bool)
        v
   ee_velocity     inverse kinematics + Stretch Body or sim   (robot)
        |
        v
   /joint_states, TF odom -> base_link, /ee_velocity/ee_path
```

- **`cbf_filter`** clamps the velocity on each free axis to `[-α(p - min), α(max - p)]`, so the EE slows as it nears a wall and can always move away from it. Commands on the other axes are dropped, and a PI correction holds the EE in place along them.
- **`ee_velocity`** solves for joint velocities with weighted damped least squares, using Pinocchio. If any joint exceeds its limit, all joints are scaled down together to preserve direction. By default the wrist is held at a fixed pose and left out of the solution.

| Package | Contents |
|---|---|
| `stretch_ee_vel_control` | Controller, CBF filter, live plotting tools, and launch files |
| `stretch_ee_vel_ctrl_interfaces` | `RelativeMove` message and `keyboard_teleop` |

## Requirements

- ROS 2. The laptop side is developed on Kilted.
- [`stretch_ros2`](https://github.com/hello-robot/stretch_ros2), for `stretch_description` and, on the robot, `stretch_core`
- Pinocchio, NumPy, and Matplotlib
- `robot_state_publisher`, `xacro`, and RViz
- On the robot only: Stretch Body, and a Stretch that has been homed

The launch files load `stretch_description/urdf/stretch.urdf`. If your `stretch_ros2` checkout doesn't have that file, generate it using the `stretch_description` instructions or pass another URDF with `description_file:=`.

## Installation

```bash
cd <your_ws>/src
git clone https://github.com/KThompson2002/stretch_cbf_control.git
git clone -b humble https://github.com/hello-robot/stretch_ros2.git   # if not already installed

sudo apt install ros-$ROS_DISTRO-pinocchio ros-$ROS_DISTRO-xacro \
  ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-rviz2 \
  python3-numpy python3-matplotlib

cd <your_ws>
colcon build --packages-up-to stretch_ee_vel_control stretch_description
source install/setup.bash
```

Build on both the laptop and the robot, and source the workspace in every terminal.

## Quick start: simulation

Start the simulated controller, CBF filter, and RViz:

```bash
ros2 launch stretch_ee_vel_control cbf_filter.launch.py sim:=true \
  plane:=yz reference_frame:=base_link use_base:=false
```

In a second terminal, start the keyboard teleop:

```bash
ros2 run stretch_ee_vel_ctrl_interfaces keyboard_teleop
```

The simulator tracks velocities perfectly and enforces joint limits, but it doesn't model dynamics or contact.

## Running on the robot

> **Safety:** Keep the runstop within reach and clear the area around the robot. The filter only limits the EE position. It does not detect obstacles or protect the rest of the robot's body. Check the workspace bounds in RViz before sending commands.

1. **Robot:** home it if needed, and make sure `stretch_driver` and other programs using Stretch Body are stopped.

   ```bash
   stretch_robot_home.py
   ```

2. **Robot:** start the controller.

   ```bash
   ros2 launch stretch_ee_vel_control velocity_sim.launch.py \
     sim:=false rviz:=false use_base:=false
   ```

   `sim` defaults to `true`, so `sim:=false` is required to move the real robot.

3. **Laptop:** start the filter and RViz.

   ```bash
   ros2 launch stretch_ee_vel_control cbf_filter.launch.py \
     plane:=yz reference_frame:=base_link
   ```

4. **Laptop:** run `keyboard_teleop` or your own command publisher.

On the robot, `use_base` and `use_base_rotation` must be passed to `velocity_sim.launch.py`. `cbf_filter.launch.py` only uses them with `sim:=true`.

### Networking

Both machines need the same `ROS_DOMAIN_ID` and must be able to discover each other. For a wired connection using Cyclone DDS, install `ros-$ROS_DISTRO-rmw-cyclonedds-cpp`, create `~/cyclonedds.xml` with your network interface and peer addresses, then run this in each terminal:

```bash
source ros_cable.sh
```

The script sets the domain ID to 31, selects Cyclone DDS, and points it at `~/cyclonedds.xml`. That file is machine-specific and isn't included here.

### Wrist camera

To stream color from the gripper's D405, run this on the robot:

```bash
ros2 launch stretch_ee_vel_control wrist_camera.launch.py
```

Use `color_profile:=WIDTHxHEIGHTxFPS` to change the stream (default `424x240x15`) and `enable_depth:=true` to add depth. The compressed topic, `/gripper_camera/color/image_rect_raw/compressed`, requires `ros-$ROS_DISTRO-image-transport-plugins` on the robot.

## Keyboard controls

| Key | Action | Key | Action |
|---|---|---|---|
| `a` / `d` | +x / -x | `o` | Open gripper |
| `x` / `z` | +y / -y | `p` | Close gripper |
| `w` / `s` | +z / -z | `e` | Zero velocity |
| `c` / `v` | Rotate + / - about z | `q` | Quit |

Hold a key to keep moving; motion stops about 0.25 s after the last command. Speed defaults to 0.05 m/s and can be changed with `--ros-args -p scale_by:=0.03`.

Rotation has little effect with the default launch settings, because the wrist is held and base rotation is off.

## Choosing a motion mode

`plane` sets which axes the EE can move along. In `base_link`, x is the drive direction, the arm extends along **-y**, and the lift moves along **+z**.

| `plane` | Motion | `reference_frame` | `use_base` |
|---|---|---|---|
| `y` | Arm only | `base_link` | `false` |
| `z` | Lift only | `base_link` | `false` |
| `yz` | Arm and lift | `base_link` | `false` |
| `x`, `xy`, `xyz` | Includes driving the base | `odom` | `true` |

Modes that include x need `odom`: driving the base doesn't change the EE position in `base_link`, so the x bounds would never take effect.

### Filter parameters

These are the main `cbf_filter` parameters. The full list, with comments, is in [`cbf_filter.py`](stretch_ee_vel_control/stretch_ee_vel_control/cbf_filter.py).

| Parameter | Default | Meaning |
|---|---|---|
| `x_min`, `x_max` | -0.3, 0.1 | x bounds (m) |
| `y_min`, `y_max` | -0.75, -0.4 | y bounds (m) |
| `z_min`, `z_max` | 0.8, 1.1 | z bounds (m) |
| `cbf_alpha` | 1.1 | Boundary gain; lower values start slowing the EE farther from the wall |
| `home_x`, `home_y`, `home_z` | `center`, `max`, `min` | Home position per axis: `min`, `max`, `center`, or `random` |
| `home_speed_max` | 0.05 | Homing speed limit (m/s) |

Launch arguments cover `plane`, `reference_frame`, `gripper_mode`, `home_y`, and `home_z`. Bounds and gains are read continuously, so they can be changed while the filter is running:

```bash
ros2 param set /cbf_filter z_max 1.0
```

### Gripper modes

- **`velocity`** (launch default): the gripper moves while open or close commands arrive, and stops when they do.
- **`latch`** (default when running the node directly): one command fully opens or closes the gripper.

### Services

Both use `std_srvs/srv/Trigger`.

| Service | Action |
|---|---|
| `/cbf_filter/home` | Moves the EE to its home position and returns when it arrives or times out (30 s). Motion commands are ignored meanwhile. |
| `/ee_velocity/stop` | Zeroes joint velocities and clears the EE path. It isn't latched, so new commands will move the robot again. |

```bash
ros2 service call /cbf_filter/home std_srvs/srv/Trigger
```

## Plotting tools

These live plots compare commanded and measured motion. They use only ROS interfaces, so they can run on the laptop.

```bash
# EE position
ros2 run stretch_ee_vel_control ee_tracking_plot --ros-args -p plane:=yz

# Gripper position and velocity (requires gripper_mode:=velocity)
ros2 run stretch_ee_vel_control gripper_tracking_plot
```

Closing the window saves a CSV and PNG to `~/.ros/ee_tracking` or `~/.ros/gripper_tracking`. Set `log_dir` to change the location.

## Troubleshooting

| Symptom | Check |
|---|---|
| `Waiting for /robot_description ...` doesn't clear | `robot_state_publisher` is running and the URDF path is valid |
| `Robot is not homed` | Run `stretch_robot_home.py` on the robot |
| `Stretch Body startup failed` | Stop `stretch_driver` or any other process using the robot |
| `TF lookup failed` in `cbf_filter` | `ee_velocity` is running, and both machines share a domain ID and can discover each other |
| Commands arrive but the robot doesn't move | The runstop is released, commands repeat faster than every 0.25 s, and the axis is enabled by `plane` and `use_base` |
