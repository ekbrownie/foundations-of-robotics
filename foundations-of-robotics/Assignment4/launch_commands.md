# Launch commands used

Simulator:
    ros2 launch aruco_localization localization.launch.py

Real robot:
    ros2 launch aruco_localization localization.launch.py robot:=real port:=/dev/ttyACM0 enable_motors:=true camera_x:=0.13 camera_z:=0.03 camera_pitch:=12
