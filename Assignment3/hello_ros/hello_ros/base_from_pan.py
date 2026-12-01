"""Try it yourself, exercise 2: turn the leader's shoulder_pan into a base rotation.

This node listens to arm_commands (what the leader arm says) and publishes base_commands, so that
twisting the leader's shoulder_pan makes the robot's base rotate. The further you twist, the
faster the base turns. Near the middle there is a dead zone, so the base stays still when your
hand is roughly centred.

Topics
    arm_commands   (in)  std_msgs/Float64MultiArray, 6 values; index 0 is shoulder_pan in degrees
    base_commands  (out) std_msgs/Float64MultiArray, 3 values: forward m/s, left m/s, turn deg/s

Parameters
    gain       turn speed per degree of pan, in (deg/s) per deg   (default 1.0)
    deadband   pan angles smaller than this, in degrees, give no turn   (default 5.0)
    max_turn   the fastest the base may turn, in deg/s   (default 45.0)
    rate_hz    how often base_commands is published   (default 10.0)

A base command expires after 0.5 s in sim_node and robot_node, so this node republishes on a timer
instead of only when an arm command arrives. If the leader stops publishing, this node sends a stop.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

ARM_COMMAND_TIMEOUT = 0.5  # seconds without arm_commands before we stop the base


class BaseFromPan(Node):
    def __init__(self):
        super().__init__("base_from_pan")
        self.declare_parameter("gain", 1.0)
        self.declare_parameter("deadband", 5.0)
        self.declare_parameter("max_turn", 45.0)
        self.declare_parameter("rate_hz", 10.0)

        self.pan = None             # latest shoulder_pan from arm_commands, in degrees
        self.last_command_time = None

        self.create_subscription(Float64MultiArray, "arm_commands", self.on_arm_command, 10)
        self.base_pub = self.create_publisher(Float64MultiArray, "base_commands", 10)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)
        self.create_timer(1.0, self.report)
        self.turn = 0.0
        self.get_logger().info("base_from_pan started. Twist the leader's shoulder_pan to turn the base.")

    def on_arm_command(self, msg):
        if len(msg.data) != 6:
            self.get_logger().warn(f"arm_commands needs 6 values, got {len(msg.data)}. Ignored.")
            return
        self.pan = float(msg.data[0])
        self.last_command_time = self.get_clock().now()

    def pan_to_turn(self, pan):
        gain = self.get_parameter("gain").value
        deadband = self.get_parameter("deadband").value
        max_turn = self.get_parameter("max_turn").value

        if abs(pan) < deadband:
            return 0.0
        # Start from zero at the edge of the dead zone, so the base does not jump to a speed.
        excess = abs(pan) - deadband
        turn = min(gain * excess, max_turn)
        return turn if pan > 0 else -turn

    def on_timer(self):
        fresh = (
            self.last_command_time is not None
            and (self.get_clock().now() - self.last_command_time).nanoseconds / 1e9 < ARM_COMMAND_TIMEOUT
        )
        self.turn = self.pan_to_turn(self.pan) if fresh else 0.0
        self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, self.turn]))

    def report(self):
        if self.pan is None:
            self.get_logger().info("Waiting for arm_commands ...")
        else:
            self.get_logger().info(f"pan {self.pan:6.1f} deg  ->  turn {self.turn:6.1f} deg/s")


def main():
    rclpy.init()
    node = BaseFromPan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Send one stop so the base does not keep turning for the last 0.5 s.
        if rclpy.ok():
            node.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()