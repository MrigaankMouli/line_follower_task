"""Convert the steering correction and line status into a ROS velocity command."""

from math import cos

from geometry_msgs.msg import Twist


class CmdVelConverter:
    def __init__(
        self, linear_speed: float, lost_line_turn_speed: float, max_turn_speed: float
    ):
        self.linear_speed = linear_speed
        self.lost_line_turn_speed = lost_line_turn_speed
        self.max_turn_speed = max_turn_speed
        self.last_seen_side = 1  

    def to_twist(self, error: float | None, angular_z: float) -> Twist:
        twist = Twist()
        if error is None:
            twist.angular.z = self.lost_line_turn_speed * self.last_seen_side
            return twist

        if error < 0:
            self.last_seen_side = -1
        elif error > 0:
            self.last_seen_side = 1

        twist.linear.x = self.linear_speed * max(0.0, cos(error))
        twist.angular.z = max(-self.max_turn_speed, min(self.max_turn_speed, angular_z))
        return twist
