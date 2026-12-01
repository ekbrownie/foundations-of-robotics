# ROS 2 Robot Control and Keyboard Manipulation

The team explored ROS 2 communication and controlled a LeKiwi-mounted robotic arm using forward and inverse kinematics. A keyboard-typing task translates letter commands into hover, press and lift waypoints.

## Implementation

- `hello_ros/`: leader publishes joint commands at 20 Hz; follower compares commands with measured joint states; base rotation uses a deadband, speed limit and command timeout.
- `arm_control/`: Rodrigues rotations for forward kinematics; numerical Jacobian and weighted damped least-squares inverse kinematics with joint limits.
- `keyboard_typer.py`: joint-space waypoint interpolation, integral feedback to compensate for tracking error and correction limits.
- `teleop_sim.launch.py`: connects a physical leader arm to the course simulator.

## Demonstration

With the course ROS 2 workspace and `lekiwi_ros`/`lekiwi_sim` dependencies installed, the typing launch file starts the simulator and control nodes:

```bash
ros2 launch arm_control typing_sim.launch.py
ros2 topic pub --once /key std_msgs/msg/String "{data: a}"
```

**Configuration note:** the archived keyboard controller currently selects `REAL_KEYS`, not `SIM_KEYS`. Review key coordinates, press depth and joint limits before using simulation or physical hardware. The supplied code has not been rerun here.

This is collaborative coursework; see the repository-level attribution.
