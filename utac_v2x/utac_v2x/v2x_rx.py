import csv
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from utac_v2x.messages import decode
from utac_v2x.transports import UdpReceiver


class V2xRx(Node):
    def __init__(self):
        super().__init__('v2x_rx')
        d = lambda name, default: self.declare_parameter(name, default).value
        self.station = d('station_id', 'VIKIBOX')      # pour ignorer ses propres messages
        self.encoding = d('encoding', 'json')
        transport, port = d('transport', 'unicast'), d('port', 5006)
        out_dir = os.path.expanduser(d('csv_dir', '~/utac_v2x_logs'))

        self.rx = UdpReceiver(port, d('iface', ''))
        self.pubs = {k: self.create_publisher(String, f'/v2x/rx/{k.lower()}', 10)
                     for k in ('CAM', 'CPM', 'DENM')}
        self.stats = {}            # (station, type) -> {first, last, recv, lat}
        self.bytes = 0

        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, time.strftime(f'{transport}_%Y%m%d_%H%M%S.csv'))
        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t_recv', 'transport', 'src_ip', 'station', 'type', 'seq',
                         'bytes', 'latency_ms', 'n_objects', 'denm_state', 'denm_dist'])
        self.transport = transport

        self.create_timer(0.005, self.poll)      # relever le courrier toutes les 5 ms
        self.create_timer(1.0, self.report)      # bilan chaque seconde
        self.get_logger().info(f'ecoute UDP :{port} ({transport}) -> {self.path}')

    def poll(self):
        for data, addr in self.rx.poll():
            now = time.time()
            m = decode(data, self.encoding)
            if m is None or m.get('station') == self.station:
                continue                         # invalide, ou c'est moi
            key = (m.get('station', '?'), m['type'])
            s = self.stats.get(key)
            if s is None or m['seq'] < s['last'] - 100:      # nouveau, ou emetteur relance
                s = self.stats[key] = {'first': m['seq'], 'last': m['seq'], 'recv': 0, 'lat': [],
                                      'seen': set(), 'dup': 0}
            if m['seq'] in s['seen']:
                s['dup'] += 1          # doublon : compte, mais ignore
                continue
            s['seen'].add(m['seq'])
            s['recv'] += 1
            s['last'] = max(s['last'], m['seq'])
            lat = (now - m['t_send']) * 1000
            s['lat'].append(lat)
            self.bytes += len(data)
            self.w.writerow([f'{now:.4f}', self.transport, addr[0], key[0], key[1], m['seq'],
                             len(data), f'{lat:.2f}', len(m.get('objects', [])),
                             m.get('state', ''), m.get('dist', '')])
            if key[1] in self.pubs:
                self.pubs[key[1]].publish(String(data=data.decode()))
            if key[1] == 'DENM':
                self.get_logger().warn(f'DENM {m.get("state")} {m.get("dist") or ""}')

    def report(self):
        parts = []
        for (st, k), s in sorted(self.stats.items()):
            exp = s['last'] - s['first'] + 1
            lat = sorted(s['lat'][-200:])
            parts.append(f'{st}/{k} {s["recv"]}/{exp} ({100 * (1 - s["recv"] / exp):.1f} % pertes,'
                         f' lat med {lat[len(lat) // 2]:.1f} ms, doublons {s["dup"]})')
        self.get_logger().info((' | '.join(parts) or 'rien recu...') +
                               f' | {self.bytes * 8 / 1000:.0f} kbit/s')
        self.bytes = 0
        self.f.flush()


def main():
    rclpy.init()
    node = V2xRx()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
