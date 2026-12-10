"""Benchmark UDP unicast (même principe que ws_bench).
role:=server -> serveur d'écho UDP (renvoie chaque datagramme reçu à son expéditeur)
role:=client -> envoie des datagrammes à rate_hz, mesure le RTT, compte les pertes,
                écrit un CSV et affiche les statistiques à la fin.
Différence clé avec WebSocket (TCP) : pas de connexion, pas de retransmission.
Un datagramme perdu est PERDU (compté), au lieu d'être renvoyé (et retardé).
"""
import csv
import socket
import statistics
import threading
import time

import rclpy
from rclpy.node import Node


class UdpBench(Node):
    def __init__(self):
        super().__init__('udp_bench')
        self.role = self.declare_parameter('role', 'server').value
        self.host = self.declare_parameter('host', '0.0.0.0').value
        self.port = self.declare_parameter('port', 9100).value
        self.rate_hz = self.declare_parameter('rate_hz', 10.0).value
        self.payload_bytes = self.declare_parameter('payload_bytes', 200).value
        self.count = self.declare_parameter('count', 1000).value
        self.timeout_s = self.declare_parameter('timeout_s', 1.0).value
        self.late_ms = self.declare_parameter('late_ms', 40.0).value
        self.csv_path = self.declare_parameter('csv_path', '/tmp/udp_bench.csv').value
        self.done = False

        target = self.run_server if self.role == 'server' else self.run_client
        threading.Thread(target=target, daemon=True).start()

    # ---------- Serveur d'écho ----------
    def run_server(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind((self.host, self.port))
        self.get_logger().info(f'Serveur UDP (écho) sur {self.host}:{self.port}')
        n = 0
        while True:
            data, addr = sock.recvfrom(65535)
            sock.sendto(data, addr)
            n += 1
            self.get_logger().info(f'{n} datagrammes renvoyés (dernier de {addr[0]})',
                                   throttle_duration_sec=2.0)

    # ---------- Client de mesure ----------
    def run_client(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        dest = (self.host, self.port)
        pad = b'x' * max(0, self.payload_bytes - 4)
        period = 1.0 / self.rate_hz
        rtts, lost = [], 0
        self.get_logger().info(
            f'UDP vers {dest[0]}:{dest[1]} : {self.count} datagrammes de '
            f'{self.payload_bytes} o à {self.rate_hz} Hz')

        with open(self.csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['seq', 'rtt_ms'])
            for seq in range(self.count):
                t0 = time.perf_counter()
                sock.sendto(seq.to_bytes(4, 'big') + pad, dest)
                rtt = None
                deadline = t0 + self.timeout_s
                while True:  # attendre l'écho de CE datagramme (ignorer les échos en retard)
                    remaining = deadline - time.perf_counter()
                    if remaining <= 0:
                        break
                    sock.settimeout(remaining)
                    try:
                        reply, _ = sock.recvfrom(65535)
                    except socket.timeout:
                        break
                    if int.from_bytes(reply[:4], 'big') == seq:
                        rtt = (time.perf_counter() - t0) * 1000.0
                        break
                if rtt is None:
                    lost += 1
                    writer.writerow([seq, 'lost'])
                else:
                    rtts.append(rtt)
                    writer.writerow([seq, f'{rtt:.3f}'])
                time.sleep(max(0.0, period - (time.perf_counter() - t0)))

        self.print_stats(rtts, lost)
        self.done = True

    def print_stats(self, rtts, lost):
        log = self.get_logger()
        if not rtts:
            log.error('Aucun écho reçu (serveur lancé ? pare-feu ? bonne IP ?)')
            return
        s = sorted(rtts)
        n = len(s)
        late = sum(v > self.late_ms for v in s)
        log.info('===== Résultats UDP =====')
        log.info(f'reçus {n}/{self.count}  perdus {lost} ({100 * lost / self.count:.1f} %)')
        log.info(f'RTT moy {statistics.mean(s):.2f} ms | médiane {statistics.median(s):.2f} ms '
                 f'| p95 {s[int(0.95 * (n - 1))]:.2f} ms | min {s[0]:.2f} | max {s[-1]:.2f}')
        log.info(f'gigue (écart-type) {statistics.pstdev(s):.2f} ms')
        log.info(f'RTT > {self.late_ms} ms : {late} ({100 * late / n:.1f} % des reçus)')
        log.info(f'CSV : {self.csv_path}')


def main():
    rclpy.init()
    node = UdpBench()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
