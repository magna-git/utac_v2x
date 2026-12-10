"""Pipeline LiDAR -> obstacles
Étape 1 : crop box (+ ego)   Étape 2 : voxel grid   Étape 3 : retrait du sol (RANSAC)
Entrée : input_topic (/velodyne_points sur le Vikibox, /lidar_points sur l'AMI)
Sorties : /points_obstacles (sans sol)  /points_ground (le sol, pour vérifier)
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class LidarObjects(Node):
    def __init__(self):
        super().__init__('lidar_objects')
        self.input_topic = self.declare_parameter('input_topic', '/velodyne_points').value
        # Étape 1 : zone utile (repère du LiDAR, en mètres)
        self.x_min = self.declare_parameter('x_min', -15.0).value
        self.x_max = self.declare_parameter('x_max', 15.0).value
        self.y_min = self.declare_parameter('y_min', -10.0).value
        self.y_max = self.declare_parameter('y_max', 10.0).value
        self.z_min = self.declare_parameter('z_min', -2.0).value
        self.z_max = self.declare_parameter('z_max', 2.0).value
        self.ego_enable = self.declare_parameter('ego_enable', False).value
        self.ego_x = self.declare_parameter('ego_x', [-1.5, 1.0]).value
        self.ego_y = self.declare_parameter('ego_y', [-0.8, 0.8]).value
        # Étape 2 : voxel grid (0.0 = désactivé)
        self.voxel_size = self.declare_parameter('voxel_size', 0.1).value
        # Étape 3 : sol (RANSAC)
        self.ground_enable = self.declare_parameter('ground_enable', True).value
        self.lidar_height = self.declare_parameter('lidar_height', 1.0).value
        self.ground_thresh = self.declare_parameter('ground_thresh', 0.15).value
        self.ransac_iters = self.declare_parameter('ransac_iters', 100).value
        self.ground_max_angle = self.declare_parameter('ground_max_angle', 15.0).value

        self.rng = np.random.default_rng()
        self.sub = self.create_subscription(
            PointCloud2, self.input_topic, self.callback, qos_profile_sensor_data)
        self.pub_obs = self.create_publisher(PointCloud2, '/points_obstacles', 10)
        self.pub_ground = self.create_publisher(PointCloud2, '/points_ground', 10)
        self.get_logger().info(f'lidar_objects prêt (étapes 1-2-3), entrée {self.input_topic}')

    def callback(self, msg):
        pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([pts['x'], pts['y'], pts['z']], axis=-1)
        n_in = len(xyz)

        # ----- Étape 1 : crop box -----
        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        keep = ((x > self.x_min) & (x < self.x_max) &
                (y > self.y_min) & (y < self.y_max) &
                (z > self.z_min) & (z < self.z_max))
        if self.ego_enable:
            ego = ((x > self.ego_x[0]) & (x < self.ego_x[1]) &
                   (y > self.ego_y[0]) & (y < self.ego_y[1]))
            keep &= ~ego
        xyz = xyz[keep]
        n_crop = len(xyz)

        # ----- Étape 2 : voxel grid -----
        if self.voxel_size > 0.0 and len(xyz) > 0:
            xyz = self.voxel_grid(xyz, self.voxel_size)
        n_voxel = len(xyz)

        # ----- Étape 3 : retrait du sol -----
        ground = np.empty((0, 3), dtype=np.float32)
        if self.ground_enable and len(xyz) > 0:
            is_ground = self.ransac_ground(xyz)
            ground, xyz = xyz[is_ground], xyz[~is_ground]

        self.pub_obs.publish(point_cloud2.create_cloud_xyz32(msg.header, xyz))
        self.pub_ground.publish(point_cloud2.create_cloud_xyz32(msg.header, ground))
        self.get_logger().info(
            f'brut {n_in} -> crop {n_crop} -> voxel {n_voxel} '
            f'-> sol {len(ground)} / obstacles {len(xyz)}',
            throttle_duration_sec=2.0)

    @staticmethod
    def voxel_grid(xyz, size):
        idx = np.floor(xyz / size).astype(np.int32)
        _, inv, counts = np.unique(idx, axis=0, return_inverse=True, return_counts=True)
        inv = inv.ravel()
        sums = np.stack([np.bincount(inv, weights=xyz[:, k]) for k in range(3)], axis=1)
        return (sums / counts[:, None]).astype(np.float32)

    def ransac_ground(self, xyz):
        """Renvoie un masque booléen : True = point du sol."""
        cand = xyz[xyz[:, 2] < -self.lidar_height + 0.4]
        if len(cand) < 3:
            self.get_logger().warn('Pas assez de candidats sol (vérifier lidar_height)',
                                   throttle_duration_sec=5.0)
            return np.zeros(len(xyz), dtype=bool)

        cos_max = np.cos(np.radians(self.ground_max_angle))
        best_n, best_d, best_count = None, None, 0
        for _ in range(self.ransac_iters):
            p = cand[self.rng.choice(len(cand), 3, replace=False)]
            n = np.cross(p[1] - p[0], p[2] - p[0])
            norm = np.linalg.norm(n)
            if norm < 1e-6:
                continue
            n = n / norm
            if n[2] < 0:
                n = -n
            if n[2] < cos_max:
                continue
            d = -n.dot(p[0])
            count = np.count_nonzero(np.abs(cand @ n + d) < self.ground_thresh)
            if count > best_count:
                best_n, best_d, best_count = n, d, count

        if best_n is None:
            self.get_logger().warn('Aucun plan sol trouvé', throttle_duration_sec=5.0)
            return np.zeros(len(xyz), dtype=bool)

        signed = xyz @ best_n + best_d
        return signed < self.ground_thresh


def main():
    rclpy.init()
    node = LidarObjects()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
