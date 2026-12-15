"""Récepteur d'alertes V2V (côté véhicule qui reçoit) + page web de suivi.
transport:=tous      : les deux à la fois (défaut du vikibox.launch.py) : l'AMI choisit seule
transport:=websocket : se connecte au serveur obstacle_alert (ws://host:port)
transport:=udp       : écoute les datagrammes sur udp_port
Renvoie chaque message en écho (mesure du temps côté émetteur) et republie en ROS :
  JSON -> /v2v/alert        (std_msgs/String)
  CAM  -> /v2v/cam          (std_msgs/String, état du véhicule émetteur)
  CDR  -> /v2v/alert_point  (geometry_msgs/PointStamped)
Page web : http://<IP de cette machine>:web_port
  /           tableau de bord comparatif (web/dashboard.html)
  /classique  vue détaillée (état du véhicule, CAM ETSI)
  /status     données en direct (JSON)
  /ref        enregistre la position GPS actuelle de l'AMI comme point de référence (distance)
Paramètres ref_lat / ref_lon : point de référence fixe (routeur ou Vikibox), sinon via /ref.
"""
import asyncio
import collections
import json
import math
import socket
import threading
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
import websockets

try:   # CAM ETSI décodé (option etsi:=true) : sudo apt install ros-$ROS_DISTRO-etsi-its-messages
    from etsi_its_cam_msgs.msg import CAM
    from udp_msgs.msg import UdpPacket
except ImportError:
    CAM = None

LINK_TIMEOUT_S = 2.0   # sans message pendant 2 s -> LIEN PERDU
CAM_RX_WINDOW = 300    # taux de réception calculé sur les 300 derniers numéros de mini-CAM


def haversine_m(lat1, lon1, lat2, lon2):
    """Distance au sol entre deux points GPS (mètres)."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def load_dashboard():
    """Page tableau de bord installée dans share/v2v_bench/web (sinon à côté des sources)."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory('v2v_bench'), 'web', 'dashboard.html'))
    except Exception:
        pass
    candidates.append(os.path.join(os.path.dirname(__file__), '..', 'web', 'dashboard.html'))
    for c in candidates:
        if os.path.isfile(c):
            with open(c, encoding='utf-8') as f:
                return f.read()
    return None


class AlertReceiver(Node):
    def __init__(self):
        super().__init__('alert_receiver')
        self.transport = self.declare_parameter('transport', 'websocket').value
        self.host = self.declare_parameter('host', '172.20.67.39').value
        self.port = self.declare_parameter('port', 9001).value          # WebSocket
        self.udp_port = self.declare_parameter('udp_port', 9101).value  # UDP
        self.echo = self.declare_parameter('echo', True).value
        self.web_port = self.declare_parameter('web_port', 8080).value
        ref_lat = float(self.declare_parameter('ref_lat', float('nan')).value)
        ref_lon = float(self.declare_parameter('ref_lon', float('nan')).value)
        self.ref = None if math.isnan(ref_lat) or math.isnan(ref_lon) else (ref_lat, ref_lon)
        self.cam_seqs = collections.deque(maxlen=CAM_RX_WINDOW)
        self.dashboard = load_dashboard()

        self.count = 0
        self.lock = threading.Lock()
        self.status = {'alerts': 0, 'heartbeats': 0, 'last_msg': 0.0, 'last_alert': None,
                       'encoding': None, 'com': None, 'rtt_ms': None, 'rtt_med_ms': None, 'rtt_max_ms': None,
                       'danger': False, 'started': time.time(),
                       'cam': None, 'cam_count': 0, 'cam_time': 0.0, 'cam_json_bytes': None,
                       'etsi': None, 'etsi_count': 0, 'etsi_time': 0.0, 'etsi_bytes': None}
        self.alert_times = collections.deque(maxlen=500)

        self.pub_json = self.create_publisher(String, '/v2v/alert', 10)
        self.pub_cdr = self.create_publisher(PointStamped, '/v2v/alert_point', 10)
        self.pub_cam = self.create_publisher(String, '/v2v/cam', 10)
        if CAM is not None:
            self.create_subscription(CAM, '/etsi_its_conversion/cam/out', self.on_etsi_cam, 10)
            self.create_subscription(UdpPacket, '/etsi_its_conversion/udp/in', self.on_etsi_udp, 10)
        else:
            self.get_logger().info('etsi_its_cam_msgs absent : affichage du CAM ETSI désactivé')

        if self.transport in ('udp', 'tous'):
            threading.Thread(target=self.run_udp, daemon=True).start()
        if self.transport in ('websocket', 'tous'):
            loop = asyncio.new_event_loop()
            threading.Thread(target=loop.run_until_complete,
                             args=(self.run_ws(),), daemon=True).start()
        threading.Thread(target=self.run_web, daemon=True).start()

    # ---------- WebSocket ----------
    async def run_ws(self):
        uri = f'ws://{self.host}:{self.port}'
        while True:  # reconnexion automatique si l'émetteur n'est pas encore lancé
            try:
                async with websockets.connect(uri, max_size=None, compression=None) as ws:
                    self.get_logger().info(f'Connecté à {uri} (écho={self.echo})')
                    async for msg in ws:
                        if self.echo:
                            await ws.send(msg)  # renvoi immédiat, avant tout traitement
                        self.on_message(msg)
            except Exception as e:
                if self.transport == 'tous':   # normal tant que l'AMI est en UDP
                    self.get_logger().info(f'WebSocket : AMI {uri} pas en mode websocket pour l\'instant, '
                                           'nouvel essai chaque seconde', throttle_duration_sec=60.0)
                else:
                    self.get_logger().warn(f'Connexion à {uri} impossible ou perdue ({e}), '
                                           'nouvel essai dans 1 s', throttle_duration_sec=5.0)
            await asyncio.sleep(1.0)

    # ---------- UDP ----------
    def run_udp(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind(('0.0.0.0', self.udp_port))
        self.get_logger().info(f'Écoute UDP sur le port {self.udp_port} (écho={self.echo})')
        recent = {}   # broadcast : le même message peut arriver par le câble ET par le Wi-Fi
        while True:
            msg, addr = sock.recvfrom(65535)
            now = time.monotonic()
            key = (addr, msg)
            if now - recent.get(key, -10.0) < 2.0:      # doublon : ni écho ni comptage
                with self.lock:
                    self.status['doublons'] = self.status.get('doublons', 0) + 1
                continue
            recent[key] = now
            if len(recent) > 4000:
                recent = {k: t for k, t in recent.items() if now - t < 2.0}
            if self.echo:
                sock.sendto(msg, addr)  # renvoi immédiat à l'expéditeur
            self.on_message(msg)

    # ---------- Traitement commun ----------
    def on_message(self, msg):
        now = time.time()
        if isinstance(msg, bytes) and msg[:1] == b'{':   # JSON reçu en UDP (octets)
            msg = msg.decode()

        if isinstance(msg, str):                          # JSON
            data = json.loads(msg)
            if data.get('type') == 'heartbeat':
                with self.lock:
                    self.status['last_msg'] = now
                    self.status['heartbeats'] += 1
                    self.status['danger'] = data.get('danger', False)
                    self.status['encoding'] = data.get('encoding')
                    self.status['com'] = data.get('com')
                    self.status['method_rx'] = data.get('method')
                    for k in ('rtt_ms', 'rtt_med_ms', 'rtt_max_ms',
                              'cam_rtt_ms', 'cam_rtt_med_ms', 'cam_rtt_max_ms'):
                        self.status[k] = data.get(k)
                return
            if data.get('type') == 'cam':
                with self.lock:
                    seq = data.get('seq')
                    if isinstance(seq, int):
                        if self.cam_seqs and seq < self.cam_seqs[-1] - 50:
                            self.cam_seqs.clear()          # l'émetteur a redémarré
                        self.cam_seqs.append(seq)
                    self.status['last_msg'] = now
                    self.status['cam'] = data
                    self.status['cam_count'] += 1
                    self.status['cam_time'] = now
                    self.status['cam_json_bytes'] = len(msg)
                self.pub_cam.publish(String(data=msg))
                return
            if data.get('type') == 'ouverture':          # message technique (broadcast), pas une alerte
                return
            self.pub_json.publish(String(data=msg))
            alert = {'x': data.get('x'), 'y': data.get('y'), 'dist': data.get('dist')}
            enc = 'json'
            preview = msg[:80]
        else:                                             # CDR
            p = deserialize_message(msg, PointStamped)
            self.pub_cdr.publish(p)
            alert = {'x': round(p.point.x, 2), 'y': round(p.point.y, 2),
                     'dist': round(math.hypot(p.point.x, p.point.y), 2)}
            enc = 'cdr'
            data = {}
            preview = f'CDR x={p.point.x:.2f} y={p.point.y:.2f} ({len(msg)} o)'

        with self.lock:
            self.count += 1
            self.status['alerts'] = self.count
            self.status['last_msg'] = now
            self.status['last_alert'] = alert
            self.status['encoding'] = enc
            if data.get('rtt_ms') is not None:
                for k in ('rtt_ms', 'rtt_med_ms', 'rtt_max_ms'):
                    self.status[k] = data.get(k)
            self.alert_times.append(now)
        self.get_logger().info(f'{self.count} alertes reçues | dernière : {preview}',
                               throttle_duration_sec=2.0)

    # ---------- Page web ----------
    def on_etsi_udp(self, msg):
        with self.lock:
            self.status['etsi_bytes'] = len(msg.data)

    def on_etsi_cam(self, m):
        """Valeurs du CAM ETSI décodé, telles que reçues (entiers ETSI) + leur traduction."""
        p = m.cam.cam_parameters
        rp = p.basic_container.reference_position
        hf = p.high_frequency_container.basic_vehicle_container_high_frequency

        def val(field, scale):
            v = field.value
            return None if v == type(field).UNAVAILABLE else v * scale

        e = {
            'station_id': m.header.station_id.value,
            'raw': {'speed': hf.speed.speed_value.value,
                    'drive_direction': hf.drive_direction.value,
                    'heading': hf.heading.heading_value.value,
                    'yaw_rate': hf.yaw_rate.yaw_rate_value.value,
                    'long_acc': hf.longitudinal_acceleration.longitudinal_acceleration_value.value,
                    'lat': rp.latitude.value, 'lon': rp.longitude.value,
                    'length': hf.vehicle_length.vehicle_length_value.value,
                    'width': hf.vehicle_width.value},
            'speed_kmh': val(hf.speed.speed_value, 0.036),
            'heading_deg': val(hf.heading.heading_value, 0.1),
            'yaw_rate_degs': val(hf.yaw_rate.yaw_rate_value, 0.01),
            'long_acc_ms2': val(hf.longitudinal_acceleration.longitudinal_acceleration_value, 0.1),
            'lat': val(rp.latitude, 1e-7), 'lon': val(rp.longitude, 1e-7),
            'length_m': val(hf.vehicle_length.vehicle_length_value, 0.1),
            'width_m': val(hf.vehicle_width, 0.1),
            'drive_direction': {0: 'forward', 1: 'backward'}.get(hf.drive_direction.value, 'unavailable'),
        }
        with self.lock:
            self.status['etsi'] = e
            self.status['etsi_count'] += 1
            self.status['etsi_time'] = time.time()

    def snapshot(self):
        now = time.time()
        with self.lock:
            s = dict(self.status)
            rate = sum(1 for t in self.alert_times if now - t <= 1.0)
        s['link_ok'] = s['last_msg'] > 0 and (now - s['last_msg']) < LINK_TIMEOUT_S
        s['since_last_s'] = round(now - s['last_msg'], 1) if s['last_msg'] else None
        s['rate'] = rate
        s['method'] = s.get('method_rx') or self.transport
        s['cam_age_s'] = round(now - s['cam_time'], 1) if s['cam_time'] else None
        s['etsi_age_s'] = round(now - s['etsi_time'], 1) if s['etsi_time'] else None
        s['etsi_available'] = CAM is not None
        # taux de réception : numéros de mini-CAM reçus / numéros envoyés (fenêtre glissante)
        with self.lock:
            seqs = list(self.cam_seqs)
            ref = self.ref
        if len(seqs) >= 10:
            span = max(seqs) - min(seqs) + 1
            got = len(set(seqs))
            s['cam_rx_span'], s['cam_rx_got'] = span, got
            s['cam_rx_pct'] = round(100.0 * got / span, 1)
        # distance AMI <-> point de référence (GPS du mini-CAM)
        c = s.get('cam') or {}
        s['ref'] = list(ref) if ref else None
        if ref and c.get('lat') is not None and c.get('lon') is not None:
            s['ref_dist_m'] = round(haversine_m(ref[0], ref[1], c['lat'], c['lon']), 1)
        return s

    def set_ref_from_cam(self):
        with self.lock:
            c = self.status.get('cam') or {}
            if c.get('lat') is None or c.get('lon') is None:
                return None
            self.ref = (c['lat'], c['lon'])
        self.get_logger().info(f'Point de référence enregistré : {self.ref[0]:.7f}, {self.ref[1]:.7f}')
        return self.ref

    def run_web(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith('/status'):
                    body = json.dumps(node.snapshot()).encode()
                    ctype = 'application/json'
                elif self.path.startswith('/ref'):
                    ref = node.set_ref_from_cam()
                    body = json.dumps({'ok': ref is not None, 'ref': ref}).encode()
                    ctype = 'application/json'
                elif self.path.startswith('/classique') or node.dashboard is None:
                    body = PAGE.encode()
                    ctype = 'text/html; charset=utf-8'
                else:
                    body = node.dashboard.encode()
                    ctype = 'text/html; charset=utf-8'
                self.send_response(200)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):   # pas de log à chaque rafraîchissement
                pass

        srv = ThreadingHTTPServer(('0.0.0.0', self.web_port), Handler)
        self.get_logger().info(f'Page web : http://<IP de cette machine>:{self.web_port}')
        srv.serve_forever()


PAGE = """<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>V2V · AMI → Vikibox</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--ink:#16202b;--mute:#6b7785;--line:#e3e8ee;
 --ok:#12805c;--okbg:#e3f5ee;--ko:#c0392b;--kobg:#fdecea;--warn:#b26a00;--accent:#1f6feb}
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--ink)}
header{display:flex;align-items:center;gap:14px;flex-wrap:wrap;padding:16px 24px;background:var(--card);border-bottom:1px solid var(--line)}
header h1{font-size:18px;margin:0;font-weight:650;letter-spacing:.2px}
header h1 span{color:var(--mute);font-weight:500}
.pill{padding:6px 14px;border-radius:999px;font-weight:650;font-size:14px;display:flex;align-items:center;gap:8px}
.pill .dot{width:9px;height:9px;border-radius:50%;background:currentColor}
.p-ok{background:var(--okbg);color:var(--ok)}.p-ko{background:var(--kobg);color:var(--ko)}.p-wait{background:#eceff3;color:var(--mute)}
.p-ok .dot{animation:pulse 1.4s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.3}}
.chip{margin-left:auto;font-size:13px;color:var(--mute);border:1px solid var(--line);border-radius:8px;padding:5px 10px}
main{max-width:1100px;margin:0 auto;padding:20px 24px 30px}
h2{font-size:13px;text-transform:uppercase;letter-spacing:.8px;color:var(--mute);margin:22px 0 10px;font-weight:650}
.grid{display:grid;gap:14px}
.g4{grid-template-columns:repeat(4,minmax(0,1fr))}.g3{grid-template-columns:repeat(3,minmax(0,1fr))}
@media(max-width:800px){.g4,.g3{grid-template-columns:repeat(2,minmax(0,1fr))}}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px 18px}
.lbl{font-size:13px;color:var(--mute)}
.big{font-size:34px;font-weight:700;margin-top:6px;font-variant-numeric:tabular-nums}
.big small{font-size:15px;color:var(--mute);font-weight:500;margin-left:4px}
.sub{font-size:12.5px;color:var(--mute);margin-top:6px}
.etsi{font-size:12px;color:var(--accent);margin-top:8px;font-family:ui-monospace,Menlo,Consolas,monospace}
.etsi.na{color:var(--mute)}
.alert{border-radius:14px;padding:16px 20px;font-size:20px;font-weight:700;display:flex;align-items:center;gap:12px}
.a-ok{background:var(--okbg);color:var(--ok)}.a-ko{background:var(--kobg);color:var(--ko)}.a-wait{background:#eceff3;color:var(--mute)}
.alert .meta{margin-left:auto;font-size:14px;font-weight:500;opacity:.85}
svg.spark{width:100%;height:46px;margin-top:8px}
.veh{display:grid;grid-template-columns:1.1fr 1fr 1fr;gap:14px}
@media(max-width:800px){.veh{grid-template-columns:1fr}}
.speed{display:flex;align-items:baseline;gap:8px}
.speed .num{font-size:60px;font-weight:750;line-height:1;font-variant-numeric:tabular-nums}
.dir{display:inline-block;margin-top:10px;padding:5px 12px;border-radius:8px;font-weight:650;font-size:14px;background:#eceff3;color:var(--mute)}
.dir.fwd{background:#e6efff;color:var(--accent)}.dir.bwd{background:#fff3e0;color:var(--warn)}
.compass{display:flex;align-items:center;gap:16px}
.na-txt{color:var(--mute);font-weight:600}
.badge{font-size:12px;padding:3px 8px;border-radius:6px;background:#fff3e0;color:var(--warn);font-weight:650}
.badge.ok{background:var(--okbg);color:var(--ok)}
footer{font-size:12.5px;color:var(--mute);margin-top:22px;line-height:1.6}
</style></head><body>
<header>
 <h1>V2V <span>· AMI → Vikibox</span></h1>
 <div id="pill" class="pill p-wait"><span class="dot"></span><span id="pilltxt">En attente…</span></div>
 <div class="chip" id="meth">—</div>
</header>
<main>
 <div id="alert" class="alert a-wait"><span id="alerttxt">En attente des messages de l'AMI</span><span class="meta" id="alertmeta"></span></div>

 <h2>Temps de réception (AMI → Vikibox) · <span id="src" style="text-transform:none;letter-spacing:0;font-weight:500">—</span></h2>
 <div class="grid g4">
  <div class="card"><div class="lbl">D'habitude (médiane)</div><div class="big" id="med">—</div><div class="sub">la moitié des messages arrivent plus vite</div></div>
  <div class="card"><div class="lbl">Dernier message</div><div class="big" id="last">—</div>
   <svg class="spark" id="spark" viewBox="0 0 120 46" preserveAspectRatio="none"><polyline id="sparkline" fill="none" stroke="#1f6feb" stroke-width="1.6" points=""/></svg></div>
  <div class="card"><div class="lbl">Le pire (200 derniers)</div><div class="big" id="max">—</div><div class="sub">le message le plus lent</div></div>
  <div class="card"><div class="lbl">Alertes reçues</div><div class="big" id="n">0</div><div class="sub"><span id="rate">0</span> par seconde</div></div>
 </div>

 <h2>État de l'AMI (CAM)</h2>
 <div class="veh">
  <div class="card">
   <div class="lbl">Vitesse</div>
   <div class="speed"><span class="num" id="cv">—</span><span class="lbl">km/h</span></div>
   <span class="dir" id="cd">sens inconnu</span>
   <div class="etsi" id="ev"></div><div class="etsi" id="ed"></div>
  </div>
  <div class="card">
   <div class="lbl">Cap</div>
   <div class="compass">
    <svg width="96" height="96" viewBox="-50 -50 100 100">
     <circle r="46" fill="none" stroke="#e3e8ee" stroke-width="2"/>
     <text y="-33" text-anchor="middle" font-size="11" fill="#6b7785" font-weight="700">N</text>
     <text x="35" y="4" text-anchor="middle" font-size="10" fill="#9aa4af">E</text>
     <text y="41" text-anchor="middle" font-size="10" fill="#9aa4af">S</text>
     <text x="-35" y="4" text-anchor="middle" font-size="10" fill="#9aa4af">O</text>
     <g id="needle" style="transition:transform .4s"><polygon points="0,-30 7,6 0,0 -7,6" fill="#9aa4af"/></g>
    </svg>
    <div><div class="big" id="ch">—</div><div class="sub">0° = nord, sens horaire</div></div>
   </div>
   <div class="etsi" id="eh"></div>
  </div>
  <div class="card">
   <div class="lbl">Lacet (rotation)</div><div class="big" id="cy">—</div>
   <div class="sub">positif = vers la gauche</div>
   <div class="etsi" id="ey"></div>
   <div class="lbl" style="margin-top:14px">Accélération longitudinale</div>
   <div style="font-weight:650;font-size:18px;margin-top:4px" id="ca">—</div>
   <div class="etsi" id="ea"></div>
  </div>
 </div>
 <div class="grid g3" style="margin-top:14px">
  <div class="card"><div class="lbl">Position <span class="badge" id="gps">attente GPS</span></div><div style="font-weight:650;font-size:18px;margin-top:8px" id="cp">—</div><div class="etsi" id="ep"></div></div>
  <div class="card"><div class="lbl">Taille du véhicule</div><div style="font-weight:650;font-size:18px;margin-top:8px" id="cs">—</div><div class="etsi" id="es"></div></div>
  <div class="card"><div class="lbl">Mini-CAM JSON reçus</div><div class="big" id="cn">0</div><div class="sub" id="cage">aucun pour l'instant</div></div>
 </div>
 <h2>CAM ETSI (UPER) reçu et décodé</h2>
 <div class="grid g3">
  <div class="card"><div class="lbl">CAM ETSI reçus</div><div class="big" id="en">0</div><div class="sub" id="eage">—</div></div>
  <div class="card"><div class="lbl">Taille d'un CAM ETSI (UPER)</div><div class="big" id="esz">—</div><div class="sub">octets réellement reçus en UDP</div></div>
  <div class="card"><div class="lbl">Taille du mini-CAM JSON</div><div class="big" id="jsz">—</div><div class="sub">même contenu, en texte</div></div>
 </div>
 <footer>Temps de réception = temps aller de l'AMI au Vikibox, estimé par l'AMI (aller-retour mesuré ÷ 2).
 Les grandes valeurs viennent du mini-CAM JSON ; les lignes bleues sont les valeurs réellement reçues dans le CAM ETSI
 (EN 302 637-2) après décodage UPER ; « inconnu » = constante UNAVAILABLE.
 Page mise à jour toutes les 0,5 s.</footer>
</main>
<script>
const $=id=>document.getElementById(id), fr=(v,d=1)=>Number(v).toFixed(d).replace('.',',');
const ms=v=>v==null?'—':fr(v/2)+'<small>ms</small>';
const hist=[];
// ligne bleue = valeur réellement reçue dans le CAM ETSI décodé (option etsi:=true)
function etsi(el,raw,unk,txt){
 if(raw===undefined){el.className='etsi na';el.textContent='CAM ETSI : pas reçu';return;}
 el.className='etsi'+(raw==unk?' na':'');
 el.textContent='CAM ETSI reçu : '+raw+(raw==unk?' (inconnu)':' '+txt);}
async function tick(){
 try{
  const s=await (await fetch('/status',{cache:'no-store'})).json();
  const P=$('pill'),A=$('alert');
  if(!s.last_msg){P.className='pill p-wait';$('pilltxt').textContent='En attente…';}
  else if(s.link_ok){P.className='pill p-ok';$('pilltxt').textContent='Lien OK';}
  else{P.className='pill p-ko';$('pilltxt').textContent='Lien perdu ('+fr(s.since_last_s)+' s)';}
  $('meth').textContent=(s.method||'—').toUpperCase()+' · '+(s.encoding||'—').toUpperCase();
  if(!s.last_msg){A.className='alert a-wait';$('alerttxt').textContent="En attente des messages de l'AMI";$('alertmeta').textContent='';}
  else if(s.danger){A.className='alert a-ko';$('alerttxt').textContent='⚠ Obstacle devant l’AMI'+(s.last_alert?' à '+fr(s.last_alert.dist)+' m':'');$('alertmeta').textContent=s.rate+' alertes/s';}
  else{A.className='alert a-ok';$('alerttxt').textContent='Route dégagée devant l’AMI';$('alertmeta').textContent='';}
  const surAlertes=s.rtt_med_ms!=null, M=surAlertes?'':'cam_';   // alertes si disponibles, sinon mini-CAM
  $('med').innerHTML=ms(s[M+'rtt_med_ms']);$('last').innerHTML=ms(s[M+'rtt_ms']);$('max').innerHTML=ms(s[M+'rtt_max_ms']);
  $('src').textContent=surAlertes?'mesuré sur les alertes':(s.cam_rtt_med_ms!=null?'mesuré sur les mini-CAM (pas d’alerte en cours)':'pas encore de mesure');
  $('n').textContent=(s.alerts||0).toLocaleString('fr-FR');$('rate').textContent=s.rate||0;
  const lastv=s[M+'rtt_ms'];
  if(lastv!=null){hist.push(lastv/2);if(hist.length>60)hist.shift();
   const mx=Math.max(1,...hist);$('sparkline').setAttribute('points',hist.map((v,i)=>(i*120/59).toFixed(1)+','+(44-v/mx*40).toFixed(1)).join(' '));}
  const c=s.cam;
  const E=s.etsi&&s.etsi_age_s!=null&&s.etsi_age_s<2?s.etsi:null, R=E?E.raw:{};
  // vitesse + sens (valeurs du mini-CAM JSON ; ligne bleue = CAM ETSI réellement reçu)
  const sp=c&&c.speed_kmh!=null?c.speed_kmh:null;
  $('cv').textContent=sp==null?'—':fr(Math.abs(sp),0);
  etsi($('ev'),E?R.speed:undefined,16383,'(0,01 m/s)');
  const dd=c?c.drive_direction:'unavailable',D=$('cd');
  D.className='dir'+(dd==='forward'?' fwd':dd==='backward'?' bwd':'');
  D.textContent=dd==='forward'?'▲ marche avant':dd==='backward'?'▼ marche arrière':'sens inconnu'+(c&&c.sens_raw!=null?' (CAN = '+c.sens_raw+')':'');
  etsi($('ed'),E?R.drive_direction:undefined,2,'(0 avant, 1 arrière)');
  // cap
  const h=c&&c.heading_deg!=null?c.heading_deg:null;
  $('ch').innerHTML=h==null?'<span class="na-txt">—</span>':fr(h)+'°';
  $('needle').style.transform='rotate('+(h||0)+'deg)';
  $('needle').firstElementChild.setAttribute('fill',h==null?'#c9d0d8':'#c0392b');
  etsi($('eh'),E?R.heading:undefined,3601,'(0,1°)');
  // lacet, accélération
  const y=c&&c.yaw_rate_degs!=null?c.yaw_rate_degs:null;
  $('cy').innerHTML=y==null?'<span class="na-txt">—</span>':fr(y,2)+'<small>°/s</small>';
  etsi($('ey'),E?R.yaw_rate:undefined,32767,'(0,01 °/s)');
  const a=c&&c.long_acc_ms2!=null?c.long_acc_ms2:null;
  $('ca').textContent=a==null?'—':fr(a,2)+' m/s²';
  etsi($('ea'),E?R.long_acc:undefined,161,'(0,1 m/s²)');
  // position
  const ok=c&&c.lat!=null;
  $('gps').className='badge'+(ok?' ok':'');$('gps').textContent=ok?'GPS OK':'attente GPS';
  $('cp').textContent=ok?c.lat.toFixed(6)+', '+c.lon.toFixed(6):'non disponible';
  etsi($('ep'),E?R.lat:undefined,900000001,'/ '+(E?R.lon:'')+' (1e-7°)');
  // taille
  $('cs').textContent=c?fr(c.length_m,2)+' × '+fr(c.width_m,2)+' m':'—';
  etsi($('es'),E?R.length:undefined,1023,'× '+(E?R.width:'')+' (0,1 m)');
  // CAM ETSI : compteur et taille réelle
  $('en').textContent=(s.etsi_count||0).toLocaleString('fr-FR');
  $('eage').textContent=!s.etsi_available?'paquets ETSI non installés sur cette machine':
    s.etsi_count?('station '+s.etsi.station_id+' · dernier il y a '+fr(s.etsi_age_s)+' s'):'vikibox_etsi.launch.py non lancé';
  $('esz').textContent=s.etsi_bytes!=null?s.etsi_bytes+' octets':'—';
  $('jsz').textContent=s.cam_json_bytes!=null?s.cam_json_bytes+' octets':'—';
  $('cn').textContent=(s.cam_count||0).toLocaleString('fr-FR');
  $('cage').textContent=s.cam_count?'dernier il y a '+fr(s.cam_age_s)+' s':"aucun pour l'instant";
 }catch(e){$('pill').className='pill p-ko';$('pilltxt').textContent='Page déconnectée du récepteur';}
}
setInterval(tick,500);tick();
</script></body></html>"""


def main():
    rclpy.init()
    node = AlertReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
