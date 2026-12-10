"""Benchmark WebSocket (TCP) entre deux machines.

role:=server -> serveur d'écho (renvoie chaque message reçu)
role:=client -> envoie des paquets à rate_hz, mesure le RTT (aller-retour),
                écrit un CSV et affiche les statistiques à la fin.

Le RTT est mesuré sur l'horloge du client seul : pas besoin de synchroniser
les horloges des deux machines.
"""
import asyncio
import csv
import statistics
import threading
import time

import rclpy
from rclpy.node import Node
import websockets


class WsBench(Node):
    def __init__(self):
        super().__init__('ws_bench')
        self.role = self.declare_parameter('role', 'server').value
        self.host = self.declare_parameter('host', '0.0.0.0').value
        self.port = self.declare_parameter('port', 9000).value
        self.rate_hz = self.declare_parameter('rate_hz', 10.0).value
        self.payload_bytes = self.declare_parameter('payload_bytes', 200).value
        self.count = self.declare_parameter('count', 1000).value
        self.csv_path = self.declare_parameter('csv_path', '/tmp/ws_bench.csv').value
        self.done = False

        target = self.run_server if self.role == 'server' else self.run_client
        loop = asyncio.new_event_loop()
        threading.Thread(target=lambda: loop.run_until_complete(target()),
                         daemon=True).start()

    # ---------------- Serveur d'écho ----------------
    async def run_server(self):
        async def echo(ws, path=None):  # path=None : compatible websockets 10 à 13+
            self.get_logger().info('Client connecté')
            async for msg in ws:
                await ws.send(msg)
            self.get_logger().info('Client déconnecté')

        async with websockets.serve(echo, self.host, self.port, max_size=None, compression=None):
            self.get_logger().info(f'Serveur WebSocket sur ws://{self.host}:{self.port}')
            await asyncio.Future()  # tourne indéfiniment

    # ---------------- Client de mesure ----------------
    async def run_client(self):
        uri = f'ws://{self.host}:{self.port}'
        self.get_logger().info(f'Connexion à {uri} ...')
        rtts, lost = [], 0
        pad = b'x' * max(0, self.payload_bytes - 4)
        period = 1.0 / self.rate_hz

        async with websockets.connect(uri, max_size=None, compression=None) as ws:
            self.get_logger().info(
                f'Connecté. {self.count} paquets de {self.payload_bytes} o à {self.rate_hz} Hz')
            with open(self.csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['seq', 'rtt_ms'])
                for seq in range(self.count):
                    t0 = time.perf_counter_ns()
                    await ws.send(seq.to_bytes(4, 'big') + pad)
                    try:
                        while True:  # ignore une éventuelle réponse en retard
                            reply = await asyncio.wait_for(ws.recv(), timeout=1.0)
                            if int.from_bytes(reply[:4], 'big') == seq:
                                break
                        rtt = (time.perf_counter_ns() - t0) / 1e6
                        rtts.append(rtt)
                        writer.writerow([seq, f'{rtt:.3f}'])
                    except asyncio.TimeoutError:
                        lost += 1
                        writer.writerow([seq, 'lost'])
                    elapsed = (time.perf_counter_ns() - t0) / 1e9
                    await asyncio.sleep(max(0.0, period - elapsed))

        self.print_stats(rtts, lost)
        self.done = True

    def print_stats(self, rtts, lost):
        log = self.get_logger()
        if not rtts:
            log.error('Aucune réponse reçue.')
            return
        s = sorted(rtts)
        p95 = s[int(0.95 * (len(s) - 1))]
        log.info('===== Résultats WebSocket =====')
        log.info(f'reçus {len(rtts)}/{self.count}  perdus {lost} '
                 f'({100 * lost / self.count:.1f} %)')
        log.info(f'RTT moy {statistics.mean(s):.2f} ms | médiane {statistics.median(s):.2f} ms '
                 f'| p95 {p95:.2f} ms | min {s[0]:.2f} | max {s[-1]:.2f}')
        log.info(f'gigue (écart-type) {statistics.pstdev(s):.2f} ms')
        log.info(f'CSV : {self.csv_path}')


def main():
    rclpy.init()
    node = WsBench()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
