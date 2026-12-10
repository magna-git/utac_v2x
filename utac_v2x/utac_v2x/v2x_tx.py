import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, PointCloud2
from sensor_msgs_py import point_cloud2

from utac_v2x.messages import MessageFactory
from utac_v2x.perception import PerceptionParams, detect
from utac_v2x.transports import UdpSender


class V2xTx(Node):
    def __init__(self):
        super().__init__('v2x_tx')
        # 1) lire TOUS les parametres (valeurs par defaut = secours, le YAML decide)
        d = lambda name, default: self.declare_parameter(name, default).value
        self.p = PerceptionParams(
            x_min=d('x_min', 0.5), x_max=d('x_max', 30.0), y_half=d('y_half', 5.0),
            ground_method=d('ground_method', 'percentile'),
            h_min=d('h_min', 0.30), h_max=d('h_max', 2.50), cell=d('cell', 0.20),
            min_points=d('min_points', 8), corridor_half=d('corridor_half', 1.0))
        self.rate_div = d('rate_div', 2)
        self.danger_dist = d('danger_dist', 8.0)
        self.denm_repeat = d('denm_repeat_s', 0.5)
        transport, dest, port = d('transport', 'unicast'), d('dest', '127.0.0.1'), d('port', 5006)

        # 2) construire les briques
        self.tx = UdpSender(transport, dest, port)
        self.msg = MessageFactory(d('station_id', 'AMI'), d('encoding', 'json'))
        self.rng = np.random.default_rng(0)
        self.frame, self.denm_active, self.last_denm, self.last_log = 0, False, 0.0, 0.0
        self.sent = {'CAM': 0, 'CPM': 0, 'DENM': 0}
        self.fix = None

        # 3) s'abonner aux capteurs
        self.create_subscription(PointCloud2, d('lidar_topic', '/lidar_points'),
                                 self.on_cloud, qos_profile_sensor_data)
        if d('enable_cam', False):
            self.create_subscription(NavSatFix, d('cam_topic', '/fix'),
                                     self.on_fix, qos_profile_sensor_data)
            self.create_timer(1.0 / d('cam_rate_hz', 10.0), self.send_cam)
        self.get_logger().info(f'{transport} -> {dest}:{port} | sol={self.p.ground_method}')

    def send(self, kind, data):
        try:
            self.tx.send(data)
            self.sent[kind] += 1
        except OSError as e:                       # ex. reseau absent : on log, on ne plante pas
            self.get_logger().warn(f'UDP : {e}', throttle_duration_sec=2.0)

    # ---------- CAM
    def on_fix(self, msg):
        self.fix = (time.time(), msg)

    def send_cam(self):
        if self.fix is None or time.time() - self.fix[0] > 1.0:
            return                                 # pas de position recente
        m = self.fix[1]
        self.send('CAM', self.msg.cam(m.latitude, m.longitude, m.altitude))

    # ---------- CPM + DENM
    def on_cloud(self, msg):
        self.frame += 1
        if self.frame % self.rate_div:
            return
        t0 = time.perf_counter()
        t_scan = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                             skip_nans=True).astype(np.float32)
        objects, ground = detect(pts[:, 0], pts[:, 1], pts[:, 2], self.p, self.rng)
        self.send('CPM', self.msg.cpm(objects, t_scan))

        fronts = [o['front'] for o in objects if o['front'] is not None]
        nearest = min(fronts) if fronts else None
        now = time.time()
        danger = nearest is not None and nearest < self.danger_dist
        if danger and (not self.denm_active or now - self.last_denm > self.denm_repeat):
            self.send('DENM', self.msg.denm('ACTIVE', t_scan, nearest))
            self.last_denm, self.denm_active = now, True
        elif not danger and self.denm_active:
            self.send('DENM', self.msg.denm('CANCEL', t_scan))
            self.denm_active = False

        if now - self.last_log > 1.0:
            self.last_log = now
            self.get_logger().info(
                f'{len(objects)} objets | couloir {nearest} m | sol {ground} | '
                f'{(time.perf_counter() - t0) * 1000:.1f} ms | envoyes {self.sent}')


def main():
    rclpy.init()
    node = V2xTx()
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
