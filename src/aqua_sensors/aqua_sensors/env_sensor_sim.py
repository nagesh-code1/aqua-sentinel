"""Simulated gas detector, water-level sensor and temperature/humidity probe.

Samples the world's HazardField at the sensor's true position (Gazebo ground truth) and adds
sensor lag + noise. Publishes:
  /gas                          aqua_interfaces/GasReading       2 Hz
  /water_level                  aqua_interfaces/WaterLevel       5 Hz
  /environment/temperature      sensor_msgs/Temperature          1 Hz
  /environment/humidity         sensor_msgs/RelativeHumidity     1 Hz
"""
import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from aqua_interfaces.msg import GasReading, WaterLevel
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import RelativeHumidity, Temperature

from aqua_sensors.hazard_field import GASES, FirstOrderLag, HazardField, ls_slope, offset_point

WHEEL_DIAMETER = 0.22
RATE_WINDOW_S = 30.0
GAS_NOISE = {'ch4_lel_pct': 0.3, 'h2s_ppm': 0.2, 'co_ppm': 0.8, 'o2_pct': 0.03}
GAS_SENSOR_XY = (0.22, 0.15)      # gas_sensor_link in base_link
WATER_SENSOR_XY = (0.30, 0.0)     # water_level_link in base_link


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EnvSensorSim(Node):
    def __init__(self):
        super().__init__('env_sensor_sim')
        self.declare_parameter('hazard_file', '')
        self.declare_parameter('ground_truth_topic', '/model/aqua_sentinel/ground_truth')
        self.declare_parameter('gas_tau_s', 3.0)
        self.declare_parameter('frame_prefix', '')
        self.declare_parameter('seed', 7)

        path = self.get_parameter('hazard_file').value
        if not path:
            self.get_logger().warn('no hazard_file given: clean-air, dry world')
            self.field = HazardField()
        else:
            self.field = HazardField.load(path)
            self.get_logger().info(f'hazard field {path}: {len(self.field.gas_zones)} gas, '
                                   f'{len(self.field.water_zones)} water, {len(self.field.heat_sources)} heat')
        self.rng = random.Random(self.get_parameter('seed').value)
        tau = self.get_parameter('gas_tau_s').value
        self.lags = {g: FirstOrderLag(tau) for g in (*GASES, 'o2_pct')}
        self.water_lag = FirstOrderLag(0.5)
        self.prefix = self.get_parameter('frame_prefix').value
        self.pose = None
        self.last = {}
        self.rate_hist = []

        self.create_subscription(Odometry, self.get_parameter('ground_truth_topic').value, self.on_pose, 10)
        self.pub_gas = self.create_publisher(GasReading, 'gas', 10)
        self.pub_water = self.create_publisher(WaterLevel, 'water_level', 10)
        self.pub_temp = self.create_publisher(Temperature, 'environment/temperature', 10)
        self.pub_hum = self.create_publisher(RelativeHumidity, 'environment/humidity', 10)
        self.create_timer(0.5, self.tick_gas)
        self.create_timer(0.2, self.tick_water)
        self.create_timer(1.0, self.tick_env)

    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def dt(self, key):
        t = self.now_s()
        prev = self.last.get(key, t)
        self.last[key] = t
        return max(0.0, t - prev), t

    def stamp(self, msg, frame):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.prefix + frame

    def tick_gas(self):
        if self.pose is None:
            return
        dt, t = self.dt('gas')
        x, y = offset_point(self.pose[0], self.pose[1], self.pose[3], *GAS_SENSOR_XY)
        truth = self.field.gas(x, y, t)
        msg = GasReading()
        self.stamp(msg, 'gas_sensor_link')
        vals = {}
        for k, v in truth.items():
            noisy = v + self.rng.gauss(0.0, GAS_NOISE[k])
            vals[k] = max(0.0, self.lags[k].update(noisy, dt))
        msg.ch4_lel_pct = float(vals['ch4_lel_pct'])
        msg.h2s_ppm = float(vals['h2s_ppm'])
        msg.co_ppm = float(vals['co_ppm'])
        msg.o2_pct = float(vals['o2_pct'])
        self.pub_gas.publish(msg)

    def tick_water(self):
        if self.pose is None:
            return
        dt, t = self.dt('water')
        x, y = offset_point(self.pose[0], self.pose[1], self.pose[3], *WATER_SENSOR_XY)
        depth = max(0.0, self.water_lag.update(self.field.water_depth(x, y, t) + self.rng.gauss(0, 0.003), dt))
        self.rate_hist.append((t, depth))
        self.rate_hist = [(tt, d) for tt, d in self.rate_hist if t - tt <= RATE_WINDOW_S]
        # least-squares slope over a 30 s window: 3 mm sensor noise vs mm-per-10-s rises needs averaging
        rate = ls_slope(self.rate_hist) * 60.0 if t - self.rate_hist[0][0] > 2.0 else 0.0
        msg = WaterLevel()
        self.stamp(msg, 'water_level_link')
        msg.depth_m = float(depth)
        msg.rate_m_per_min = float(rate)
        msg.wheel_submersion = float(depth / WHEEL_DIAMETER)
        self.pub_water.publish(msg)

    def tick_env(self):
        if self.pose is None:
            return
        x, y, z, _ = self.pose
        t = Temperature()
        self.stamp(t, 'env_sensor_link')
        t.temperature = float(self.field.temperature(x, y, z + 0.15) + self.rng.gauss(0, 0.1))
        t.variance = 0.01
        h = RelativeHumidity()
        self.stamp(h, 'env_sensor_link')
        h.relative_humidity = float(min(1.0, max(0.0, (self.field.humidity(x, y) + self.rng.gauss(0, 0.5)) / 100.0)))
        h.variance = 2.5e-5
        self.pub_temp.publish(t)
        self.pub_hum.publish(h)


def main():
    rclpy.init()
    node = EnvSensorSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
