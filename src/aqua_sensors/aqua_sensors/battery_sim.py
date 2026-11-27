"""Battery model: 24 V Li-ion pack drained by an idle load (compute + sensors) and wheel motors.

Publishes /battery (sensor_msgs/BatteryState) at 1 Hz. `time_scale` > 1 accelerates drain so
low-battery behaviour can be demonstrated in a short simulation.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState

WHEEL_OMEGA_NOMINAL = 7.3      # rad/s at 0.8 m/s


def pack_voltage(soc: float, cells: int = 7) -> float:
    """Simple Li-ion open-circuit curve, 3.0 V (empty) .. 4.15 V (full) per cell."""
    soc = min(1.0, max(0.0, soc))
    return cells * (3.0 + 0.75 * soc + 0.4 * soc ** 3)


def power_draw(mean_abs_omega: float, idle_w: float, drive_w: float) -> float:
    return idle_w + drive_w * min(1.5, mean_abs_omega / WHEEL_OMEGA_NOMINAL)


class BatterySim(Node):
    def __init__(self):
        super().__init__('battery_sim')
        self.declare_parameter('capacity_wh', 480.0)
        self.declare_parameter('initial_soc', 1.0)
        self.declare_parameter('idle_w', 35.0)
        self.declare_parameter('drive_w', 140.0)
        self.declare_parameter('time_scale', 1.0)
        self.capacity = self.get_parameter('capacity_wh').value
        self.energy = self.capacity * self.get_parameter('initial_soc').value
        self.idle = self.get_parameter('idle_w').value
        self.drive = self.get_parameter('drive_w').value
        self.scale = self.get_parameter('time_scale').value
        self.omega = 0.0
        self.last_t = None
        self.create_subscription(JointState, 'joint_states', self.on_js, 10)
        self.pub = self.create_publisher(BatteryState, 'battery', 10)
        self.create_timer(1.0, self.tick)

    def on_js(self, msg):
        w = [abs(v) for n, v in zip(msg.name, msg.velocity) if n.endswith('wheel_joint')]
        if w:
            self.omega = sum(w) / len(w)

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        p = power_draw(self.omega, self.idle, self.drive)
        self.energy = max(0.0, self.energy - p * dt * self.scale / 3600.0)
        soc = self.energy / self.capacity
        v = pack_voltage(soc)
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(v)
        msg.current = float(-p / v)
        msg.charge = float(self.energy / v)
        msg.capacity = float(self.capacity / v)
        msg.design_capacity = msg.capacity
        msg.percentage = float(soc)
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = BatterySim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
