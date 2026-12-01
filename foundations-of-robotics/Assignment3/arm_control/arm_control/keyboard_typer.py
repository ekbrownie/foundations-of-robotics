"""KeyboardTyper node: presses a key when it is told a letter.

Subscribes:
    key           std_msgs/String: one letter out of KEY_POSITIONS, for example "a"
    arm_state     std_msgs/Float64MultiArray: where the arm is now
Publishes:
    arm_commands  std_msgs/Float64MultiArray, 6 values: 5 joint angles (deg) and the gripper (%)

For each letter the fingertip moves to a point above the key, down onto it, and back up.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from lekiwi_sim.arm_model import JOINT_LIMITS_DEG

from arm_control.kinematics import inverse_kinematics

# Where the top of each key is, in the robot's base frame (metres). These values are for the
# SIMULATED keyboard. For a real keyboard, measure your own and replace them.
SIM_KEYS = {
    "a": [0.300, 0.070, -0.012],
    "s": [0.300, 0.000, -0.012],
    "d": [0.300, -0.070, -0.012],
}

REAL_KEYS = {
    "a": [0.25440216248879416, 0.01904313396883959, -0.039204120823329136],
    "s": [0.2692896646154122, 0.01383935297697965, -0.04228031625419129],
    "d": [0.286274596471499, 0.014217917274441536, -0.043270903523709825],
}

KEY_POSITIONS = REAL_KEYS      # ← change to REAL_KEYS for the robot

HOME_POSITION = [
    KEY_POSITIONS["s"][0],
    KEY_POSITIONS["s"][1],
    KEY_POSITIONS["s"][2] + 0.05
]

HOVER_HEIGHT = 0.05   # metres above the key before and after pressing
PRESS_DEPTH = 0.001   # metres below the key's top to aim for when pressing
# PRESS_DEPTH = 0.008 # for sim
MOVE_TIME = 5.0      # seconds for each of the three moves
RATE_HZ = 20.0
FINGER_DOWN = [0.0, 0.0, -1.0]
GRIPPER_CLOSED = 0.0
MAX_ERROR = 0.005
KI = 0.05              # how fast the correction builds up
MAX_CORRECTION = 15.0  # degrees: the most the correction may ever add


class KeyboardTyper(Node):
    def __init__(self):
        super().__init__("keyboard_typer")
        self.arm_state = None
        self.waypoints = []      # joint-angle targets still to visit, each a list of 6 numbers
        self.start = None        # where the current move started
        self.steps_done = 0
        self.correction = np.zeros(5)   # one number per ARM joint (not the gripper)
        self.publisher = self.create_publisher(Float64MultiArray, "arm_commands", 10)
        self.create_subscription(String, "key", self.on_key, 10)
        self.create_subscription(Float64MultiArray, "arm_state", self.on_arm_state, 10)
        self.create_timer(1.0/RATE_HZ, self.on_timer)


        self.get_logger().info(f"KeyboardTyper started. Keys: {sorted(KEY_POSITIONS)}")

    def on_arm_state(self, msg):
        self.arm_state = list(msg.data)

    def on_key(self, msg):
        letter = msg.data.strip().lower()
        if letter not in KEY_POSITIONS and letter != "home":
            self.get_logger().warn(f"Unknown key {letter!r}. Known keys: {sorted(KEY_POSITIONS)}")
            return
        if self.waypoints:
            self.get_logger().warn("Still busy with the previous key. Ignored.")
            return
        if self.arm_state is None:
            self.get_logger().warn("No arm_state received yet.")
            return
        if letter == "home":
            targets = [HOME_POSITION]
        else:
            x, y, z = KEY_POSITIONS[letter]

            targets = [
                [x, y, z + HOVER_HEIGHT],
                [x, y, z - PRESS_DEPTH],
                [x, y, z + HOVER_HEIGHT]
            ]
        local_waypoints=[]
        
        guess = self.arm_state
        for i in range(len(targets)):
            angles, error = inverse_kinematics(targets[i], FINGER_DOWN, guess)
            if (error > MAX_ERROR):
                self.get_logger().warn(f"Target {targets[i]} is out of reach (error: {error:.3f} m).")
                return
            result = angles.tolist() + [GRIPPER_CLOSED]
            local_waypoints.append(result)
            guess= angles
        self.waypoints = local_waypoints
        self.start = self.arm_state
        self.steps_done = 0

    # def on_timer(self): # original version what was used for sim 
    #     if not self.waypoints:
    #         return
    #     total_steps = int(MOVE_TIME * RATE_HZ)
    #     self.steps_done += 1
    #     alpha = self.steps_done / total_steps
    #     start = np.array(self.start)
    #     target = np.array(self.waypoints[0])
    #     data = (((1 - alpha) * start) + (alpha * target)).tolist()
    #     self.publisher.publish(Float64MultiArray(data=data))

    #     if (self.steps_done >= total_steps):
    #         self.start = self.waypoints.pop(0)
    #         self.steps_done = 0

    def on_timer(self):  #modified version
        if not self.waypoints:
            return
        total_steps = int(MOVE_TIME * RATE_HZ)
        self.steps_done += 1
        alpha = self.steps_done / total_steps
        start = np.array(self.start)
        target = np.array(self.waypoints[0])
        desired = (1 - alpha) * start + alpha * target        # where the arm SHOULD be (6 numbers)

        # --- feedback: measure the sag and lean against it ---
        error = desired[:5] - np.array(self.arm_state[:5])    # how far off each arm joint is
        self.correction = self.correction + KI * error         # build up a little each tick
        self.correction = np.clip(self.correction, -MAX_CORRECTION, MAX_CORRECTION)  # never more than ±MAX_CORRECTION

        command = desired.copy()
        command[:5] = desired[:5] + self.correction   
        command[:5] = np.clip(command[:5], JOINT_LIMITS_DEG[:5, 0], JOINT_LIMITS_DEG[:5, 1])                            # desired + correction, arm joints only
        self.publisher.publish(Float64MultiArray(data=command.tolist()))

        if self.steps_done >= total_steps:
            actual = np.array(self.arm_state[:5])
            self.get_logger().info(
                f"Reached waypoint. desired {np.round(desired[:5], 2)}  "
                f"actual {np.round(actual, 2)}  "
                f"error {np.round(desired[:5] - actual, 2)}  "
                f"correction {np.round(self.correction, 2)}")
            self.start = self.waypoints.pop(0)
            self.steps_done = 0


def main():
    rclpy.init()
    node = KeyboardTyper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
