"""Campagne de mesures V2V, côté AMI : enchaîne les scénarios de config/campagne.yaml.

  ros2 run v2v_bench campagne --reseau netgear --essai             répétition en labo (20 s par scénario)
  ros2 run v2v_bench campagne --reseau netgear --position parking  mesure réelle (2 min par scénario)
  ros2 run v2v_bench campagne --reseau ruth --position loin --rapide   seulement les scénarios prioritaires

Pour chaque scénario : lance le launch avec ses arguments, attend, l'arrête proprement (Ctrl+C),
puis passe au suivant. Pendant ce temps, relève le signal Wi-Fi toutes les 2 s.
Tout est rangé dans ~/v2v_resultats/<date>_<reseau>/<position>_<heure>/ :
  contexte.json   réseau, position, point de référence, options
  scenarios.json  début et fin de chaque scénario
  <scenario>.csv  une ligne par écho (type, RTT, position GPS) + <scenario>.json (envoyés, perdus)
  <scenario>.log  sortie complète du launch
  signal.csv      signal Wi-Fi (dBm) et débit radio
  resume.csv, resume.md, *.png   produits par « analyse » à la fin
Ctrl+C : arrête proprement le scénario en cours et termine la campagne.
"""
import argparse
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time

import yaml

GPS_TOPIC_DEFAUT = '/ixblue_ins_driver/standard/navsatfix'


# ---------- Fichiers de configuration ----------
def share_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('v2v_bench')
    except Exception:   # hors ROS (tests) : dossier des sources
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def load_reseau(nom):
    path = os.path.join(share_dir(), 'config', 'reseau', f'{nom}.yaml')
    if not os.path.isfile(path):
        sys.exit(f'Réseau « {nom} » inconnu : fichier {path} absent.')
    r = load_yaml(path)
    manque = [k for k in ('ami_ip', 'vikibox_ip') if 'REMPLIR' in str(r.get(k, 'A_REMPLIR'))]
    if manque:
        sys.exit(f'{path} : remplir {", ".join(manque)} (commande  ip -br a  sur chaque machine).')
    return r, path


def choisir_scenarios(cfg, rapide):
    out = []
    for sc in cfg.get('scenarios', []):
        if not sc.get('actif', True):
            continue
        if rapide and not sc.get('prioritaire', False):
            continue
        out.append(sc)
    return out


# ---------- Vérifications avant de commencer ----------
def mes_ips():
    try:
        return subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=5).stdout.split()
    except Exception:
        return []


def ping(ip):
    try:
        return subprocess.run(['ping', '-c', '2', '-W', '1', ip], capture_output=True, timeout=8).returncode == 0
    except Exception:
        return False


def lire_signal(interface):
    """iw dev <interface> link -> (signal dBm, débit Mbit/s) ; (None, None) si non connecté ou inconnu."""
    if not interface or 'REMPLIR' in str(interface):
        return None, None
    try:
        out = subprocess.run(['iw', 'dev', interface, 'link'], capture_output=True, text=True, timeout=3).stdout
    except Exception:
        return None, None
    return parse_iw_link(out)


def parse_iw_link(out):
    sig = re.search(r'signal:\s*(-?\d+)\s*dBm', out)
    rate = re.search(r'tx bitrate:\s*([\d.]+)\s*MBit/s', out)
    return (int(sig.group(1)) if sig else None, float(rate.group(1)) if rate else None)


def lire_gps(topic, timeout_s=8):
    """Un message NavSatFix -> (lat, lon, status) ; None si rien reçu."""
    try:
        out = subprocess.run(['ros2', 'topic', 'echo', '--once', topic], capture_output=True,
                             text=True, timeout=timeout_s).stdout
    except Exception:
        return None
    lat = re.search(r'^latitude:\s*(-?[\d.]+)', out, re.M)
    lon = re.search(r'^longitude:\s*(-?[\d.]+)', out, re.M)
    st = re.search(r'status:\s*\n\s*status:\s*(-?\d+)', out)
    if not lat or not lon:
        return None
    return float(lat.group(1)), float(lon.group(1)), int(st.group(1)) if st else None


def verifier(reseau, cfg, forcer):
    print('\n--- Vérifications ---')
    ok = True
    ips = mes_ips()
    if reseau['ami_ip'] in ips:
        print(f'  ✓ AMI sur le bon réseau ({reseau["ami_ip"]})')
    else:
        print(f'  ✗ Cette machine n\'a pas l\'IP {reseau["ami_ip"]} du réseau « {reseau.get("nom")} » '
              f'(IP actuelles : {", ".join(ips) or "aucune"}). Mauvais Wi-Fi ?')
        ok = False
    if ping(reseau['vikibox_ip']):
        print(f'  ✓ Vikibox joignable ({reseau["vikibox_ip"]})')
    else:
        print(f'  ✗ Vikibox {reseau["vikibox_ip"]} ne répond pas au ping (allumée ? même réseau ?)')
        ok = False
    sig, rate = lire_signal(reseau.get('wifi_ami'))
    if sig is not None:
        print(f'  ✓ Signal Wi-Fi {sig} dBm, débit radio {rate} Mbit/s')
    else:
        print(f'  · Signal Wi-Fi non lu (interface « {reseau.get("wifi_ami")} » : câble ou non connectée)')
    gps = lire_gps(cfg.get('gps_topic', GPS_TOPIC_DEFAUT))
    if gps:
        print(f'  ✓ GPS {gps[0]:.6f}, {gps[1]:.6f} (status {gps[2]} ; -1 = pas de fix)')
    else:
        print('  · GPS : aucun message reçu (ATLANS éteint, à l\'intérieur, ou lancer capteurs:=true). '
              'La campagne continue, sans distance.')
    if not ok and not forcer:
        sys.exit('\nArrêt : corriger ci-dessus, ou relancer avec --forcer.')
    return gps


def ref_vikibox(ip, port=8080):
    """Point de référence enregistré par le bouton de la page web (lu sur /status de la Vikibox)."""
    import urllib.request
    try:
        with urllib.request.urlopen(f'http://{ip}:{port}/status', timeout=3) as r:
            ref = json.load(r).get('ref')
        return [float(ref[0]), float(ref[1])] if ref else None
    except Exception:
        return None


# ---------- Relevé du signal Wi-Fi ----------
class Releveur(threading.Thread):
    def __init__(self, interface, path, periode_s=2.0):
        super().__init__(daemon=True)
        self.interface, self.path, self.periode_s = interface, path, periode_s
        self.scenario = ''
        self.stop_event = threading.Event()

    def run(self):
        with open(self.path, 'w') as f:
            f.write('heure,scenario,signal_dbm,debit_mbits\n')
            while not self.stop_event.is_set():
                sig, rate = lire_signal(self.interface)
                f.write(f'{time.time():.3f},{self.scenario},{"" if sig is None else sig},'
                        f'{"" if rate is None else rate}\n')
                f.flush()
                self.stop_event.wait(self.periode_s)


# ---------- Lancement d'un scénario ----------
def commande(sc, cfg, reseau_nom, reseau, csv_path):
    prefixe = shlex.split(os.environ.get('V2V_LAUNCH_CMD', 'ros2 launch v2v_bench'))
    args = {}
    if sc['launch'] == 'ami.launch.py':
        args.update(cfg.get('commun', {}) or {})
        args.update(reseau=reseau_nom, csv=csv_path)
    else:   # autres launchs (ETSI) : IP du Vikibox
        args.update(dest=reseau['vikibox_ip'])
    args.update(sc.get('args', {}) or {})
    return prefixe + [sc['launch']] + [f'{k}:={v}' for k, v in args.items()]


def arreter(proc, nom):
    """Arrêt propre : Ctrl+C au launch SEUL (il le transmet une fois à chaque nœud).
    Avant le 18 déc., le Ctrl+C partait à tout le groupe : les nœuds le recevaient deux fois
    (de nous + relayé par launch), le 2e coupait obstacle_alert pendant l'écriture du CSV/JSON.
    Si ça ne suffit pas : SIGTERM puis SIGKILL à tout le groupe."""
    if proc.poll() is not None:
        return
    for sig, attente, groupe in ((signal.SIGINT, 20, False), (signal.SIGTERM, 5, True),
                                 (signal.SIGKILL, 5, True)):
        try:
            if groupe:
                os.killpg(proc.pid, sig)
            else:
                proc.send_signal(sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=attente)
            return
        except subprocess.TimeoutExpired:
            print(f'    {nom} : ne s\'arrête pas, signal suivant')


def resultat_rapide(csv_path):
    """Nombre d'échos par type (alerte, cam) et RTT médian, pour l'affichage immédiat."""
    if not os.path.isfile(csv_path):
        return None
    import csv
    par_type = {}
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            par_type.setdefault(row['type'], []).append(float(row['rtt_ms']))
    return {k: (len(v), sorted(v)[len(v) // 2]) for k, v in par_type.items()}


def lancer(sc, cfg, args, reseau, dossier, releveur, interrompu):
    nom = sc['nom']
    csv_path = os.path.join(dossier, f'{nom}.csv')
    cmd = commande(sc, cfg, args.reseau, reseau, csv_path)
    duree = args.duree
    print(f'\n▶ {nom}  ({duree} s)\n  {" ".join(cmd)}')
    releveur.scenario = nom
    debut = time.time()
    with open(os.path.join(dossier, f'{nom}.log'), 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        affiche = None
        try:
            while time.time() - debut < duree and proc.poll() is None and not interrompu.is_set():
                time.sleep(0.5)
                reste = int(duree - (time.time() - debut))
                if reste > 0 and reste % 15 == 0 and reste != affiche:
                    affiche = reste
                    print(f'    encore {reste} s', flush=True)
        finally:
            arreter(proc, nom)
        if proc.returncode not in (0, None, -2, 130) and time.time() - debut < duree - 1:
            print(f'  ! le launch s\'est arrêté tout seul avant la fin (code {proc.returncode}) : voir {nom}.log')
    fin = time.time()
    releveur.scenario = ''
    code = proc.returncode
    res = resultat_rapide(csv_path)
    if res:
        txt = ' | '.join(f'{k} : {n} échos, RTT médian {m:.1f} ms' for k, (n, m) in sorted(res.items()))
        print(f'  ✓ {txt}')
    else:
        print(f'  ✗ aucun résultat (voir {nom}.log)')
    if res is not None and 'alerte' not in res and cfg.get('commun', {}).get('source') == 'lidar' \
            and sc['launch'] == 'ami.launch.py':
        print('    aucune alerte : pas d\'obstacle dans la zone (0,5 à 5 m devant l\'AMI) ? '
              'Les mini-CAM mesurent quand même le lien.')
    return {'nom': nom, 'commande': cmd, 'debut': debut, 'fin': fin, 'code_retour': code,
            'echos': {k: n for k, (n, _) in (res or {}).items()}}


# ---------- Programme principal ----------
def main(argv=None):
    ap = argparse.ArgumentParser(description='Campagne de mesures V2V (côté AMI).')
    ap.add_argument('--reseau', default='netgear', help='netgear ou ruth (config/reseau/<nom>.yaml)')
    ap.add_argument('--position', default='sans_nom',
                    help='nom libre de la position : parking, loin, 25m...')
    ap.add_argument('--rapide', action='store_true', help='seulement les scénarios prioritaires')
    ap.add_argument('--essai', action='store_true', help='répétition : 20 s par scénario, vérifie que tout répond')
    ap.add_argument('--duree', type=int, help='durée de chaque scénario en secondes (remplace le YAML)')
    ap.add_argument('--config', help='autre fichier campagne.yaml')
    ap.add_argument('--dossier', default='~/v2v_resultats', help='dossier racine des résultats')
    ap.add_argument('--ref', help='point de référence « lat,lon » (remplace celui du fichier réseau)')
    ap.add_argument('--forcer', action='store_true', help='continuer malgré une vérification échouée')
    args = ap.parse_args(argv)

    cfg = load_yaml(args.config or os.path.join(share_dir(), 'config', 'campagne.yaml'))
    reseau, reseau_path = load_reseau(args.reseau)
    args.duree = args.duree or (20 if args.essai else int(cfg.get('duree_s', 120)))
    scenarios = choisir_scenarios(cfg, args.rapide)
    if not scenarios:
        sys.exit('Aucun scénario actif dans campagne.yaml.')

    position = re.sub(r'[^\w.-]+', '_', args.position)
    jour = time.strftime('%Y-%m-%d')
    dossier = os.path.join(os.path.expanduser(args.dossier), f'{jour}_{args.reseau}',
                           f'{position}_{time.strftime("%H%M%S")}' + ('_essai' if args.essai else ''))
    os.makedirs(dossier, exist_ok=True)

    total = len(scenarios) * (args.duree + int(cfg.get('pause_s', 3)) + 8)
    print(f'Campagne : réseau {args.reseau}, position « {args.position} », {len(scenarios)} scénarios '
          f'× {args.duree} s  (≈ {total // 60} min {total % 60:02d} s)')
    for sc in scenarios:
        print(f'  - {sc["nom"]}' + ('  ★' if sc.get('prioritaire') else ''))

    gps = verifier(reseau, cfg, args.forcer)

    ref = None
    if args.ref:
        lat, lon = (float(x) for x in args.ref.split(','))
        ref = [lat, lon]
    elif reseau.get('ref_lat') is not None and reseau.get('ref_lon') is not None:
        ref = [float(reseau['ref_lat']), float(reseau['ref_lon'])]
    else:   # point enregistré avec le bouton de la page web de la Vikibox
        ref = ref_vikibox(reseau['vikibox_ip'])
    print(f'Point de référence : {ref[0]:.6f}, {ref[1]:.6f}' if ref else
          'Point de référence : aucun (ni fichier réseau, ni --ref, ni bouton de la page web) : '
          'pas de distance. Il peut être ajouté après coup :  analyse <dossier> --ref lat,lon')

    contexte = {'reseau': args.reseau, 'reseau_fichier': reseau, 'position': args.position,
                'essai': args.essai, 'rapide': args.rapide, 'duree_s': args.duree,
                # premières secondes ignorées (jamais plus d'un quart du scénario)
                'stabilisation_s': 0 if args.essai else min(float(cfg.get('stabilisation_s', 10)), args.duree / 4),
                'ref': ref, 'gps_au_depart': gps, 'debut': time.time(),
                'campagne': cfg}
    with open(os.path.join(dossier, 'contexte.json'), 'w') as f:
        json.dump(contexte, f, indent=1, ensure_ascii=False)
    print(f'\nRésultats : {dossier}')

    interrompu = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: (print('\nCtrl+C : arrêt propre du scénario en cours…'),
                                             interrompu.set()))
    releveur = Releveur(reseau.get('wifi_ami'), os.path.join(dossier, 'signal.csv'))
    releveur.start()

    faits = []
    for i, sc in enumerate(scenarios):
        if interrompu.is_set():
            break
        faits.append(lancer(sc, cfg, args, reseau, dossier, releveur, interrompu))
        with open(os.path.join(dossier, 'scenarios.json'), 'w') as f:
            json.dump(faits, f, indent=1, ensure_ascii=False)
        if i < len(scenarios) - 1 and not interrompu.is_set():
            time.sleep(float(cfg.get('pause_s', 3)))
    releveur.stop_event.set()

    echecs = [s['nom'] for s in faits if not s['echos']]
    print('\n=== Campagne terminée' + (' (interrompue)' if interrompu.is_set() else '') + ' ===')
    if args.essai:
        print('Répétition : ' + ('tout répond ✓' if not echecs else f'SANS RÉSULTAT : {", ".join(echecs)}'))

    try:
        from v2v_bench.analyse import analyser
        analyser(dossier)
    except Exception as e:   # l'analyse ne doit jamais faire perdre les mesures
        print(f'Analyse impossible ({e}). Les mesures sont dans {dossier} ; relancer :  '
              f'ros2 run v2v_bench analyse {dossier}')
    return 1 if (args.essai and echecs) else 0


if __name__ == '__main__':
    sys.exit(main())
