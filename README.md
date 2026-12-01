# Foundations of Robotics

**NYU Tandon School of Engineering | ROB-GY 6003 | Fall 2026**

A collection of collaborative graduate robotics projects exploring how robots sense, estimate their state, and interact with the physical world. The work combines mathematical modeling, ROS 2 software, simulation, and experiments on a mobile manipulator.

## Selected projects

| Project | Technical focus |
|---|---|
| [Kinematics and numerical inverse kinematics](assignment_02/) | Homogeneous transformations, numerical optimization, FK/IK tests |
| [Robot control and keyboard manipulation](Assignment3/) | ROS 2 publishers/subscribers, teleoperation, damped least squares, integral feedback |
| [Mobile robot localization](Assignment4/) | ArUco pose estimation, camera calibration, particle filtering, odometry fusion |
| [Digit classification exercise](classification.py) | NumPy, nearest-neighbor classification, scikit-learn digits dataset |

## Featured result: mobile robot localization

The localization system combines wheel odometry with camera observations of mapped ArUco markers. The team evaluated estimated trajectories against ground truth and compared them with odometry-only estimates.

![Known-start localization results](Assignment4/results/l1_known.png)

See the [localization project](Assignment4/) for unknown-start results, marker errors, configuration and recorded data.

## Technologies

Python • NumPy • SciPy • ROS 2 • OpenCV • MuJoCo/LeKiwi simulation • RViz • scikit-learn

## Attribution and scope

These are collaborative course projects, incorporating course-provided starter code and shared team work. Original repository: [anabellebr22/FoundationsOfRobotics](https://github.com/anabellebr22/FoundationsOfRobotics). This portfolio organizes the supplied project files and experimental results; it does not claim sole authorship of the code. Original license declarations and AI-assisted exercise labels are retained.

The included source is a collection of project components, not a standalone ROS 2 installation. Course-provided dependencies, robot configuration and additional packages are required for some demonstrations. The code has not been end-to-end revalidated as part of this portfolio packaging.
