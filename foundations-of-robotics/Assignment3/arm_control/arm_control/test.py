from arm_control.kinematics import inverse_kinematics

keys = {
    "a": [0.256425, 0.197414, -0.042246],
    "s": [0.267779, 0.185115, -0.041917],
    "d": [0.277530, 0.171598, -0.042364],
}

# current_angles = [0, 0, 0, 0, 0]  # Replace from /arm_state
current_angles = [
    -65.010989,
     66.813187,
    -24.615385,
     66.769231,
    -98.681319,
]

for key, (x, y, z) in keys.items():
    guess = current_angles

    for name, target_z in [
        ("hover", z + 0.04),
        ("press", z - 0.001),
        ("lift", z + 0.04),
    ]:
        angles, error = inverse_kinematics(
            [x, y, target_z],
            [0, 0, -1],
            guess
        )

        print(f"{key} {name}: error = {error*1000:.2f} mm")
        guess = angles