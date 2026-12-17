"""
parking_obstacle_monitor.py — Ostacolo frontale a corto raggio durante il parcheggio.

Attivo SOLO quando /current_state == 'parking'. Durante la manovra lo stop
LiDAR "normale" (behavior_node) è disattivato perché la macchina passa vicino
alle auto parcheggiate; qui si usa una soglia molto più stretta e si
pubblica un flag che parking_executioner usa per congelare il segmento
corrente (pausa), senza uscire dal parcheggio.

Geometria LD19 (frame lidar, +x avanti, +y sinistra):
  - si considerano solo i punti nel rettangolo davanti al paraurti:
    x > 0 e |y| < w_half_m;
  - misura = min(x) dei punti superstiti;
  - trigger se misura <= front_trigger_m per trigger_count scansioni,
    rilascio se misura >= front_release_m per release_count scansioni.

  IN   /scan                     sensor_msgs/LaserScan
       /current_state            std_msgs/String
  OUT  /parking_obstacle_front   std_msgs/Bool

Nota: lo stack originale aveva anche un sensore posteriore (/lidar/back)
che pubblicava /parking_obstacle_rear. Non è più presente: l'executioner
continua ad ascoltare quel topic, che resta semplicemente sempre False.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


class ParkingObstacleMonitor(Node):
    def __init__(self):
        super().__init__('parking_obstacle_monitor')

        self.w_half = float(self.declare_parameter('w_half_m', 0.12).value)  # 0.10 paraurti + 0.02
        self.trig_thr = float(self.declare_parameter('front_trigger_m', 0.10).value)
        self.rel_thr = float(self.declare_parameter('front_release_m', 0.10).value)
        self.trig_n = int(self.declare_parameter('trigger_count', 2).value)
        self.rel_n = int(self.declare_parameter('release_count', 3).value)

        self._state = ''
        self._flag = False
        self._trig_cnt = 0
        self._rel_cnt = 0

        self.create_subscription(LaserScan, '/scan', self._cb_scan, 10)
        self.create_subscription(String, '/current_state', self._cb_state, 10)
        self.pub = self.create_publisher(Bool, '/parking_obstacle_front', 10)
        self.pub.publish(Bool(data=False))

    def _cb_state(self, msg: String):
        if msg.data == self._state:
            return
        self._state = msg.data
        self._trig_cnt = 0
        self._rel_cnt = 0
        if self._flag:  # uscendo dal parcheggio sblocca sempre
            self._set_flag(False, float('inf'))

    def _cb_scan(self, msg: LaserScan):
        if self._state != 'parking' or msg.angle_increment <= 0.0:
            return

        r_min = max(msg.range_min, 0.01)
        r_max = msg.range_max if msg.range_max > 0.0 else float('inf')
        min_x = float('inf')
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < r_min or r > r_max:
                continue
            theta = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(theta)
            if x <= 0.0 or abs(r * math.sin(theta)) > self.w_half:
                continue
            min_x = min(min_x, x)

        if not self._flag:
            self._trig_cnt = self._trig_cnt + 1 if min_x <= self.trig_thr else 0
            if self._trig_cnt >= self.trig_n:
                self._set_flag(True, min_x)
        else:
            self._rel_cnt = self._rel_cnt + 1 if min_x >= self.rel_thr else 0
            if self._rel_cnt >= self.rel_n:
                self._set_flag(False, min_x)

    def _set_flag(self, value: bool, d: float):
        self._flag = value
        self._trig_cnt = 0
        self._rel_cnt = 0
        self.pub.publish(Bool(data=value))
        if value:
            self.get_logger().warn(f'[PARK_OBS] ostacolo frontale a {d:.3f} m → pausa manovra')
        else:
            self.get_logger().info('[PARK_OBS] ostacolo rimosso')


def main(args=None):
    rclpy.init(args=args)
    node = ParkingObstacleMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
