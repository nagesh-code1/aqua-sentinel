"""Convert the 5x5-ray gpu_lidar 'sonar' cones into sensor_msgs/Range (nearest echo wins)."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range

FOV = 0.26
MIN_RANGE = 0.03
MAX_RANGE = 4.0


def nearest_echo(ranges, min_r=MIN_RANGE, max_r=MAX_RANGE):
    """Closest valid return; max_r when nothing is in range (as a real ultrasonic reports)."""
    valid = [r for r in ranges if math.isfinite(r) and min_r <= r <= max_r]
    return min(valid) if valid else max_r


class SonarNode(Node):
    def __init__(self):
        super().__init__('sonar_node')
        self.declare_parameter('sonars', ['front', 'rear', 'left', 'right'])
        self.pubs = {}
        for name in self.get_parameter('sonars').value:
            self.pubs[name] = self.create_publisher(Range, f'sonar/{name}', 10)
            self.create_subscription(LaserScan, f'sonar/{name}/raw', self._cb(name), 10)

    def _cb(self, name):
        def cb(scan):
            r = Range()
            r.header = scan.header
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = FOV
            r.min_range = MIN_RANGE
            r.max_range = MAX_RANGE
            r.range = float(nearest_echo(scan.ranges))
            self.pubs[name].publish(r)
        return cb


def main():
    rclpy.init()
    node = SonarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
