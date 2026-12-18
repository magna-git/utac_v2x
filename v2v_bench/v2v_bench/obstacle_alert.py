"""Alerte obstacle sur événement (logique DENM) + mesure de latence par écho.
Entrée : /points_obstacles
Si >= min_points dans la zone de danger pendant confirm_scans scans consécutifs -> alerte.
transport:=websocket : serveur WebSocket (port), les récepteurs se connectent à nous
transport:=udp       : datagrammes UDP envoyés à udp_dest:udp_port (le récepteur écoute)
com:=unicast (défaut) : UDP vers une seule adresse (udp_dest) ; le Wi-Fi accuse réception et renvoie
com:=broadcast        : UDP vers tout le sous-réseau (adresse x.x.x.255 déduite de udp_dest,
                        ou broadcast_addr) ; pas d'accusé de réception radio : comme le vrai V2X
Le récepteur (alert_receiver, echo:=true) renvoie chaque alerte : on mesure le RTT.
À l'arrêt (Ctrl+C) : résumé (médiane, p95, max, % en retard, pertes) + CSV.
encoding:=json (texte lisible) ou encoding:=cdr (binaire ROS 2, geometry_msgs/PointStamped)
cam_enable:=true : envoie aussi un mini-CAM (état du véhicule, JSON) à cam_rate_hz (10 Hz)
source:=lidar (défaut) : alertes déclenchées par un vrai obstacle devant le LiDAR
source:=test           : alertes générées à test_rate_hz (20/s), sans LiDAR : mesure du transport seul
CSV : une ligne par écho reçu (type alerte ou cam, RTT, position GPS) ; résumé dans <csv>.json
"""
import asyncio
import collections
import os
import csv
import json
import signal
import socket
import statistics
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import websockets

from v2v_bench.vehicle_state import VehicleState


class ObstacleAlert(Node):
    def __init__(self):
        super().__init__('obstacle_alert')
        # Zone de danger (repère du LiDAR, en mètres)
        self.zone_x = self.declare_parameter('zone_x', [0.5, 5.0]).value
        self.zone_y = self.declare_parameter('zone_y', [-1.0, 1.0]).value
        self.zone_z = self.declare_parameter('zone_z', [-2.0, 2.0]).value
        # Condition de déclenchement
        self.min_points = self.declare_parameter('min_points', 10).value
        self.confirm_scans = self.declare_parameter('confirm_scans', 3).value
        # Envoi
        self.transport = self.declare_parameter('transport', 'websocket').value
        self.encoding = self.declare_parameter('encoding', 'json').value
        self.port = self.declare_parameter('port', 9001).value                # WebSocket
        self.udp_dest = self.declare_parameter('udp_dest', '172.20.67.27').value
        self.udp_port = self.declare_parameter('udp_port', 9101).value        # UDP
        self.com = self.declare_parameter('com', 'unicast').value              # unicast | broadcast
        self.broadcast_addr = self.declare_parameter('broadcast_addr', '').value
        if self.com not in ('unicast', 'broadcast'):
            self.get_logger().warn(f"com:={self.com} inconnu, unicast utilisé")
            self.com = 'unicast'
        if self.com == 'broadcast' and self.transport != 'udp':
            self.get_logger().warn('com:=broadcast n\'existe qu\'en UDP (WebSocket = TCP, une seule connexion) : unicast utilisé')
            self.com = 'unicast'
        if self.com == 'broadcast':
            addr = self.broadcast_addr or '.'.join(self.udp_dest.split('.')[:3] + ['255'])
        else:
            addr = self.udp_dest
        self.udp_target = (addr, self.udp_port)
        # Mesure
        self.late_ms = self.declare_parameter('late_ms', 20.0).value
        self.csv_path = self.declare_parameter('csv_path', '').value or \
            f'~/v2v_results/alert_rtt_{self.transport}_{self.com}_{self.encoding}_{time.strftime("%H%M%S")}.csv'
        self.csv_path = os.path.expanduser(self.csv_path)
        self.source = self.declare_parameter('source', 'lidar').value     # lidar | test
        self.test_rate_hz = self.declare_parameter('test_rate_hz', 20.0).value
        self.t_start = time.time()
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)

        self.hits = 0          # scans consécutifs avec obstacle
        self.active = False    # alerte en cours ?
        self.seq = 0
        self.sent = 0          # alertes réellement envoyées
        self.ws_clients = set()
        self.lock = threading.Lock()
        self.pending = {}      # message envoyé -> (seq, t_envoi, heure, taille)
        self.rows = []         # mesures : (type, seq, heure, taille, rtt_ms, en_retard, lat, lon)
        self.cam_sent = 0
        self.no_echo = 0       # alertes sans écho (perdues ou trop tardives)
        self.last_rtt = None   # dernière mesure (ms), envoyée au récepteur pour sa page web
        self.recent_rtt = collections.deque(maxlen=200)
        # temps de réception des mini-CAM (mesuré à part : ne se mélange pas aux alertes)
        self.cam_pending = {}  # mini-CAM envoyé -> t_envoi
        self.cam_rtt = collections.deque(maxlen=200)
        self.cam_last_rtt = None
        self.hb_seq = 0

        if self.transport == 'udp':
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if self.com == 'broadcast':
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.sock.bind(('0.0.0.0', 0))   # port local libre : les échos reviennent ici
            if self.com == 'broadcast':      # ouvre tout de suite le passage des échos (voir send_heartbeat)
                self.sock.sendto(b'{"type": "ouverture"}', (self.udp_dest, self.udp_port))
            threading.Thread(target=self.udp_echo_loop, daemon=True).start()
            where = f'UDP {self.com} -> {self.udp_target[0]}:{self.udp_port}'
        else:
            self.loop = asyncio.new_event_loop()
            threading.Thread(target=self.loop.run_until_complete,
                             args=(self.run_server(),), daemon=True).start()
            where = f'WebSocket ws://0.0.0.0:{self.port}'

        if self.source == 'test':
            self.test_timer = self.create_timer(1.0 / self.test_rate_hz, self.send_test_alert)
            self.get_logger().info(f'source:=test : {self.test_rate_hz:g} alertes/s générées, sans LiDAR')
        else:
            self.sub = self.create_subscription(
                PointCloud2, '/points_obstacles', self.callback, qos_profile_sensor_data)
        # Battement de cœur (heartbeat) : 1 message/s, même sans obstacle,
        # pour que le récepteur sache que le lien est vivant.
        self.hb_timer = self.create_timer(1.0, self.send_heartbeat)
        # Mini-CAM : état du véhicule (vitesse, sens, position, cap...)
        self.cam_enable = self.declare_parameter('cam_enable', True).value
        self.cam_rate_hz = self.declare_parameter('cam_rate_hz', 10.0).value
        self.cam_seq = 0
        if self.cam_enable:
            self.vehicle = VehicleState(self)
            self.cam_timer = self.create_timer(1.0 / self.cam_rate_hz, self.send_cam)
            self.get_logger().info(f'Mini-CAM activé : {self.cam_rate_hz:g} Hz')
        self.get_logger().info(
            f'obstacle_alert prêt : zone x{self.zone_x} y{self.zone_y}, '
            f'{where}, encodage {self.encoding}, retard > {self.late_ms} ms')

    # ---------- Transport WebSocket ----------
    async def run_server(self):
        async def handler(ws, path=None):
            self.ws_clients.add(ws)
            self.get_logger().info(f'Récepteur connecté ({len(self.ws_clients)})')
            try:
                async for reply in ws:      # lecture des échos
                    self.on_echo(reply)
            except websockets.exceptions.ConnectionClosed:
                pass
            finally:
                self.ws_clients.discard(ws)
                self.get_logger().info(f'Récepteur déconnecté ({len(self.ws_clients)})')

        async with websockets.serve(handler, '0.0.0.0', self.port,
                                    max_size=None, compression=None):
            await asyncio.Future()

    async def ws_broadcast(self, data, seq, size):
        if not self.ws_clients:
            return
        self.remember(data, seq, size)
        for ws in list(self.ws_clients):
            try:
                await ws.send(data)
            except Exception:
                self.ws_clients.discard(ws)

    # ---------- Transport UDP ----------
    def udp_echo_loop(self):
        while True:
            reply, _ = self.sock.recvfrom(65535)
            self.on_echo(reply)

    # ---------- Mesure ----------
    def remember(self, data, seq, size):
        with self.lock:
            self.sent += 1
            self.pending[data] = (seq, time.perf_counter(), time.time(), size)
            while len(self.pending) > 2000:            # écho jamais revenu
                self.pending.pop(next(iter(self.pending)))
                self.no_echo += 1

    def on_echo(self, reply):
        t1 = time.perf_counter()
        with self.lock:
            c = self.cam_pending.pop(reply, None)
            if c is not None:                        # écho d'un mini-CAM
                t0, cseq, cwall, csize = c
                self.cam_last_rtt = (t1 - t0) * 1000.0
                self.cam_rtt.append(self.cam_last_rtt)
                lat, lon = self.position()
                self.rows.append(('cam', cseq, cwall, csize, self.cam_last_rtt,
                                  self.cam_last_rtt > self.late_ms, lat, lon))
                return
            entry = self.pending.pop(reply, None)
            if entry is None:
                return
            seq, t0, wall, size = entry
            rtt = (t1 - t0) * 1000.0
            lat, lon = self.position()
            self.rows.append(('alerte', seq, wall, size, rtt, rtt > self.late_ms, lat, lon))
            self.last_rtt = rtt
            self.recent_rtt.append(rtt)
            alerts = [r for r in self.rows if r[0] == 'alerte']
            n = len(alerts)
            late = sum(r[5] for r in alerts)
        self.get_logger().info(
            f'écho #{seq} RTT {rtt:.2f} ms | {n} mesures, {late} en retard '
            f'({100 * late / n:.1f} %)', throttle_duration_sec=2.0)

    def position(self):
        """Dernière position GPS de l'AMI (None si indisponible ou mini-CAM désactivé)."""
        v = getattr(self, 'vehicle', None)
        if v is None:
            return None, None
        try:
            c = v.cam()
            return c.get('lat'), c.get('lon')
        except Exception:
            return None, None

    def rtt_stats(self):
        with self.lock:
            r = sorted(self.recent_rtt)
            last = self.last_rtt
        if not r:
            return {'rtt_ms': None, 'rtt_med_ms': None, 'rtt_max_ms': None}
        return {'rtt_ms': round(last, 2), 'rtt_med_ms': round(r[len(r) // 2], 2),
                'rtt_max_ms': round(r[-1], 2)}

    def cam_rtt_stats(self):
        with self.lock:
            r = sorted(self.cam_rtt)
            last = self.cam_last_rtt
        if not r:
            return {'cam_rtt_ms': None, 'cam_rtt_med_ms': None, 'cam_rtt_max_ms': None}
        return {'cam_rtt_ms': round(last, 2), 'cam_rtt_med_ms': round(r[len(r) // 2], 2),
                'cam_rtt_max_ms': round(r[-1], 2)}

    def send_heartbeat(self):
        self.hb_seq += 1
        msg = {'type': 'heartbeat', 'seq': self.hb_seq, 't': time.time(),
               'method': self.transport, 'com': self.com, 'encoding': self.encoding,
               'alerts_sent': self.sent, 'danger': self.active}
        msg.update(self.rtt_stats())
        msg.update(self.cam_rtt_stats())
        # En broadcast, le battement de cœur part en UNICAST vers le Vikibox : le pare-feu de l'AMI
        # (ufw, « deny incoming ») ne laisse entrer que les réponses à une conversation qu'elle a
        # ouverte. Un écho venant de .27 n'est pas une réponse à un envoi vers .255 ; il le devient
        # dès que la même socket a aussi parlé à .27. Rien n'est modifié dans le pare-feu.
        self.transmit(json.dumps(msg), unicast=True)

    def send_cam(self):
        self.cam_seq += 1
        msg = {'type': 'cam', 'seq': self.cam_seq, 't': time.time(),
               'method': self.transport, **self.vehicle.cam()}
        data = json.dumps(msg)
        key = data.encode() if self.transport == 'udp' else data   # forme de l'écho reçu
        with self.lock:
            if self.transport == 'udp' or self.ws_clients:
                self.cam_sent += 1
            self.cam_pending[key] = (time.perf_counter(), self.cam_seq, time.time(), len(key))
            while len(self.cam_pending) > 500:                     # écho jamais revenu
                self.cam_pending.pop(next(iter(self.cam_pending)))
        self.transmit(data)
        self.get_logger().info(
            f"CAM #{self.cam_seq} : {msg['speed_kmh']} km/h, {msg['drive_direction']}, "
            f"position {'OK' if msg['lat'] is not None else 'non disponible'}",
            throttle_duration_sec=5.0)

    def transmit(self, text_or_bytes, unicast=False):
        """Envoi simple, sans mesure (heartbeat). unicast=True : toujours vers udp_dest."""
        if self.transport == 'udp':
            data = text_or_bytes.encode() if isinstance(text_or_bytes, str) else text_or_bytes
            self.sock.sendto(data, (self.udp_dest, self.udp_port) if unicast else self.udp_target)
        else:
            async def _send():
                for ws in list(self.ws_clients):
                    try:
                        await ws.send(text_or_bytes)
                    except Exception:
                        self.ws_clients.discard(ws)
            asyncio.run_coroutine_threadsafe(_send(), self.loop)

    # ---------- Détection ----------
    def callback(self, msg):
        pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([pts['x'], pts['y'], pts['z']], axis=-1)
        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        in_zone = ((x > self.zone_x[0]) & (x < self.zone_x[1]) &
                   (y > self.zone_y[0]) & (y < self.zone_y[1]) &
                   (z > self.zone_z[0]) & (z < self.zone_z[1]))
        n = int(np.count_nonzero(in_zone))

        self.hits = self.hits + 1 if n >= self.min_points else 0
        danger = self.hits >= self.confirm_scans

        if danger != self.active:  # changement d'état -> log
            self.active = danger
            self.get_logger().warn('DANGER : obstacle dans la zone' if danger
                                   else 'Zone libre')
        if not danger:
            return

        zone_pts = xyz[in_zone]
        d = np.linalg.norm(zone_pts[:, :2], axis=1)
        i = int(np.argmin(d))
        self.send_alert(msg.header.frame_id, zone_pts[i], float(d[i]), n)

    def send_test_alert(self):
        """source:=test : fausse alerte à cadence fixe (obstacle fictif à 3 m), pour mesurer le transport seul."""
        self.active = True
        self.send_alert('test', np.array([3.0, 0.0, 0.0]), 3.0, 0)

    def send_alert(self, frame_id, p, dist, n):
        self.seq += 1
        if self.encoding == 'cdr':
            m = PointStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = frame_id
            m.point.x, m.point.y, m.point.z = float(p[0]), float(p[1]), float(p[2])
            data = serialize_message(m)
        else:
            data = json.dumps({
                'type': 'obstacle', 'seq': self.seq, 't': time.time(),
                'x': round(float(p[0]), 2), 'y': round(float(p[1]), 2),
                'dist': round(dist, 2), 'n_points': n,
                'method': self.transport, **self.rtt_stats(),
            })
            if self.transport == 'udp':
                data = data.encode()   # UDP transporte des octets
        size = len(data if isinstance(data, bytes) else data.encode())

        if self.transport == 'udp':
            self.remember(data, self.seq, size)
            self.sock.sendto(data, self.udp_target)
        else:
            asyncio.run_coroutine_threadsafe(self.ws_broadcast(data, self.seq, size), self.loop)

    # ---------- Résultats ----------
    def save_results(self):
        with self.lock:
            rows = list(self.rows)
            alert_lost = self.no_echo + len(self.pending)
            cam_lost = max(self.cam_sent - sum(1 for r in rows if r[0] == 'cam'), 0)
        with open(self.csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['type', 'seq', 'heure_envoi', 'taille_octets', 'rtt_ms', 'en_retard', 'lat', 'lon'])
            for kind, seq, wall, size, rtt, late, lat, lon in rows:
                w.writerow([kind, seq, f'{wall:.6f}', size, f'{rtt:.3f}', int(late),
                            '' if lat is None else f'{lat:.7f}', '' if lon is None else f'{lon:.7f}'])
        summary = {'transport': self.transport, 'com': self.com, 'encoding': self.encoding,
                   'source': self.source, 'debut': self.t_start, 'fin': time.time(),
                   'alertes_envoyees': self.sent, 'alertes_sans_echo': alert_lost,
                   'cam_envoyes': self.cam_sent, 'cam_sans_echo': cam_lost,
                   'late_ms': self.late_ms}
        with open(os.path.splitext(self.csv_path)[0] + '.json', 'w') as f:
            json.dump(summary, f, indent=1)
        print(f'\n===== Résultats {self.transport} {self.com} {self.encoding} (écho) =====')
        for kind, sent, lost in (('alerte', self.sent, alert_lost), ('cam', self.cam_sent, cam_lost)):
            r = sorted(x[4] for x in rows if x[0] == kind)
            if not r:
                print(f'{kind:7s}: envoyés {sent}, aucun écho mesuré')
                continue
            n = len(r)
            print(f'{kind:7s}: envoyés {sent} | mesures {n} | sans écho {lost} '
                  f'({100 * lost / max(sent, 1):.1f} %) | RTT médiane {statistics.median(r):.2f} ms '
                  f'| p95 {r[int(0.95 * (n - 1))]:.2f} | max {r[-1]:.2f}')
        print(f'CSV : {self.csv_path}\n')


def main():
    rclpy.init()
    node = ObstacleAlert()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # un 2e Ctrl+C ne doit pas couper l'écriture du CSV et du bilan JSON
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.save_results()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
