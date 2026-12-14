"""Analyse des campagnes : résumé chiffré + graphiques prêts pour le jury.

  ros2 run v2v_bench analyse ~/v2v_resultats/2026-12-15_netgear/parking_103000   une position
  ros2 run v2v_bench analyse ~/v2v_resultats/2026-12-15_netgear                  toutes les positions
  ros2 run v2v_bench analyse ~/v2v_resultats                                      tout (Netgear + Ruth)
Options : --ref lat,lon (point 0 pour les distances, si absent du contexte)   --seuil 20 (ms, aller)

Latence = aller-retour mesuré par l'AMI ÷ 2 (temps aller estimé, horloges non synchronisées).
Les premières secondes de chaque scénario (stabilisation_s) sont ignorées.
Pertes = messages envoyés sans écho revenu (aller OU retour perdu).
Écrit resume.csv et resume.md dans le dossier analysé, et des PNG si matplotlib est installé.
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys

SEUIL_MS = 20.0   # 3GPP TS 22.185 : 20 ms pour les messages pré-collision


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def pct(sorted_vals, q):
    return sorted_vals[int(q * (len(sorted_vals) - 1))]


def _json(path, defaut=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return defaut


def trouver_runs(racine):
    """Dossiers de campagne (contenant contexte.json) sous racine, racine comprise."""
    runs = []
    for d, _, fichiers in os.walk(racine):
        if 'contexte.json' in fichiers:
            runs.append(d)
    return sorted(runs)


def lire_signal(run):
    path = os.path.join(run, 'signal.csv')
    par_sc = {}
    if os.path.isfile(path):
        with open(path) as f:
            for row in csv.DictReader(f):
                if row['scenario'] and row['signal_dbm']:
                    par_sc.setdefault(row['scenario'], []).append(float(row['signal_dbm']))
    return par_sc


def analyser_run(run, ref_cli=None, seuil=SEUIL_MS):
    ctx = _json(os.path.join(run, 'contexte.json'), {})
    stab = float(ctx.get('stabilisation_s', 10))
    ref = ref_cli or ctx.get('ref')
    signal_sc = lire_signal(run)
    lignes = []
    for sc in _json(os.path.join(run, 'scenarios.json'), []):
        nom = sc['nom']
        csv_path = os.path.join(run, f'{nom}.csv')
        resume = _json(os.path.join(run, f'{nom}.json'), {})
        debut = float(resume.get('debut', sc['debut']))
        rows = []
        if os.path.isfile(csv_path):
            with open(csv_path) as f:
                rows = [r for r in csv.DictReader(f) if float(r['heure_envoi']) >= debut + stab]
        sig = signal_sc.get(nom)
        for kind, cle_env, cle_perte in (('alerte', 'alertes_envoyees', 'alertes_sans_echo'),
                                         ('cam', 'cam_envoyes', 'cam_sans_echo')):
            r = [x for x in rows if x['type'] == kind]
            env = resume.get(cle_env)
            if not r and not env:
                continue
            aller = sorted(float(x['rtt_ms']) / 2 for x in r)
            dist = None
            if ref:
                d = [haversine_m(ref[0], ref[1], float(x['lat']), float(x['lon']))
                     for x in r if x.get('lat') and x.get('lon')]
                dist = statistics.median(d) if d else None
            perdus = resume.get(cle_perte)
            lignes.append({
                'reseau': ctx.get('reseau'), 'position': ctx.get('position'), 'scenario': nom,
                'type': kind, 'mesures': len(aller),
                'mediane_ms': round(statistics.median(aller), 2) if aller else None,
                'p95_ms': round(pct(aller, 0.95), 2) if aller else None,
                'max_ms': round(aller[-1], 2) if aller else None,
                'pics': sum(v > seuil for v in aller),
                'envoyes': env, 'perdus': perdus,
                'pertes_pct': round(100.0 * perdus / env, 2) if env and perdus is not None else None,
                'distance_m': round(dist, 1) if dist is not None else None,
                'signal_dbm': round(statistics.median(sig), 0) if sig else None,
                'essai': ctx.get('essai', False),
            })
    return lignes


COLS = ['reseau', 'position', 'scenario', 'type', 'mesures', 'mediane_ms', 'p95_ms', 'max_ms',
        'pics', 'envoyes', 'perdus', 'pertes_pct', 'distance_m', 'signal_dbm', 'essai']


def ecrire(lignes, dossier, seuil):
    with open(os.path.join(dossier, 'resume.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        w.writerows(lignes)
    f_ = lambda v, suf='': '—' if v is None else f'{v}{suf}'   # noqa: E731
    md = ['| Réseau | Position | Scénario | Type | Mesures | Médiane | 95 sur 100 | Pire | '
          f'Pics > {seuil:g} ms | Pertes | Distance | Signal |',
          '|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for l in lignes:
        md.append(f"| {l['reseau']} | {l['position']} | {l['scenario']} | {l['type']} | {l['mesures']} | "
                  f"{f_(l['mediane_ms'], ' ms')} | {f_(l['p95_ms'], ' ms')} | {f_(l['max_ms'], ' ms')} | "
                  f"{l['pics']} | {f_(l['pertes_pct'], ' %')} | {f_(l['distance_m'], ' m')} | "
                  f"{f_(l['signal_dbm'], ' dBm')} |")
    texte = '\n'.join(md)
    with open(os.path.join(dossier, 'resume.md'), 'w') as f:
        f.write('# Résumé des mesures V2V\n\nLatence = aller (aller-retour ÷ 2). '
                f'Pics = mesures au-dessus de {seuil:g} ms. Pertes = envoyés sans écho.\n\n' + texte + '\n')
    print('\n' + texte)


def graphiques(lignes, dossier, seuil):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib absent : pas de graphiques (resume.csv suffit ; '
              'les PNG peuvent être générés sur une autre machine avec la même commande).')
        return []
    faits = []
    # type principal par scénario : les alertes si mesurées, sinon les mini-CAM
    princ = {}
    for l in lignes:
        k = (l['reseau'], l['position'], l['scenario'])
        if l['mesures'] and (k not in princ or l['type'] == 'alerte'):
            princ[k] = l
    vals = list(princ.values())
    if not vals:
        return faits
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})

    noms = [f"{v['scenario']}  ·  {v['position']} ({v['reseau']})" for v in vals]
    y = list(range(len(vals)))[::-1]          # premier scénario en haut
    haut = max(3.0, 0.42 * len(vals) + 1.2)

    # 1. Latence par scénario (médiane, 95 sur 100, pire) : barres horizontales, noms lisibles
    fig, ax = plt.subplots(figsize=(10, haut))
    h = 0.26
    ax.barh([k + h for k in y], [v['mediane_ms'] for v in vals], h, label='médiane', color='#1f4e79')
    ax.barh(y, [v['p95_ms'] for v in vals], h, label='95 sur 100', color='#5b8fc7')
    ax.barh([k - h for k in y], [v['max_ms'] for v in vals], h, label='pire', color='#b9cfe8')
    for lim, txt, col in ((seuil, f'{seuil:g} ms pré-collision', '#2e7d32'), (100, '100 ms alerte route', '#c77700')):
        ax.axvline(lim, ls='--', lw=1, color=col)
        ax.text(lim, len(vals) - 0.4, ' ' + txt, color=col, fontsize=8, va='bottom')
    ax.set_xscale('log')
    ax.set_xlabel('latence aller (ms, échelle log)')
    ax.set_yticks(y)
    ax.set_yticklabels(noms, fontsize=8)
    ax.set_ylim(-0.6, len(vals) + 0.2)
    ax.legend(frameon=False, ncol=3, loc='lower right', bbox_to_anchor=(1, 1.0), fontsize=8)
    ax.set_title('Latence par scénario', loc='left')
    fig.tight_layout()
    p = os.path.join(dossier, 'latence_par_scenario.png')
    fig.savefig(p, dpi=150)
    plt.close(fig)
    faits.append(p)

    # 2. Pertes par scénario
    fig, ax = plt.subplots(figsize=(10, haut))
    pertes = [v['pertes_pct'] or 0 for v in vals]
    ax.barh(y, pertes, 0.6, color=['#2e7d32' if p_ < 1 else '#c77700' if p_ < 10 else '#c62828' for p_ in pertes])
    for k, p_ in zip(y, pertes):
        ax.text(p_, k, f' {p_:.1f} %', va='center', fontsize=8)
    ax.set_xlabel('messages perdus (%)  ·  vert < 1 %, orange < 10 %, rouge au-delà')
    ax.set_yticks(y)
    ax.set_yticklabels(noms, fontsize=8)
    ax.set_xlim(0, max(5, max(pertes) * 1.2))
    ax.set_title('Pertes par scénario', loc='left')
    fig.tight_layout()
    p = os.path.join(dossier, 'pertes_par_scenario.png')
    fig.savefig(p, dpi=150)
    plt.close(fig)
    faits.append(p)

    # 3. Selon la distance (si au moins 2 distances connues pour un même scénario)
    par_sc = {}
    for v in vals:
        if v['distance_m'] is not None:
            par_sc.setdefault((v['reseau'], v['scenario']), []).append(v)
    series = {k: sorted(s, key=lambda v: v['distance_m']) for k, s in par_sc.items() if len(s) >= 2}
    if series:
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4))
        for (res, sc), s in sorted(series.items()):
            d = [v['distance_m'] for v in s]
            a1.plot(d, [v['mediane_ms'] for v in s], marker='o', label=f'{sc} ({res})')
            a2.plot(d, [v['pertes_pct'] or 0 for v in s], marker='o', label=f'{sc} ({res})')
        a1.set_xlabel('distance au point de référence (m)')
        a1.set_ylabel('latence médiane aller (ms)')
        a2.set_xlabel('distance au point de référence (m)')
        a2.set_ylabel('pertes (%)')
        a1.set_title('Latence selon la distance')
        a2.set_title('Pertes selon la distance')
        a2.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        p = os.path.join(dossier, 'selon_la_distance.png')
        fig.savefig(p, dpi=150)
        plt.close(fig)
        faits.append(p)
    return faits


def analyser(dossier, ref=None, seuil=SEUIL_MS):
    dossier = os.path.expanduser(dossier)
    runs = trouver_runs(dossier)
    if not runs:
        print(f'Aucune campagne (contexte.json) dans {dossier}')
        return []
    # répétitions (--essai) ignorées dès qu'il y a de vraies mesures dans le dossier
    vrais = [r for r in runs if not _json(os.path.join(r, 'contexte.json'), {}).get('essai')]
    if vrais and len(vrais) < len(runs):
        print(f'{len(runs) - len(vrais)} répétition(s) --essai ignorée(s)')
        runs = vrais
    lignes = []
    for run in runs:
        lignes += analyser_run(run, ref, seuil)
    if not lignes:
        print('Aucune mesure trouvée.')
        return []
    ecrire(lignes, dossier, seuil)
    pngs = graphiques(lignes, dossier, seuil)
    print(f'\nRésumé : {os.path.join(dossier, "resume.md")}')
    for p in pngs:
        print(f'Graphique : {p}')
    return lignes


def main(argv=None):
    ap = argparse.ArgumentParser(description='Résumé et graphiques des campagnes V2V.')
    ap.add_argument('dossier', nargs='?', default='~/v2v_resultats')
    ap.add_argument('--ref', help='point de référence « lat,lon »')
    ap.add_argument('--seuil', type=float, default=SEUIL_MS, help='seuil des pics, en ms (aller)')
    a = ap.parse_args(argv)
    ref = [float(v) for v in a.ref.split(',')] if a.ref else None
    return 0 if analyser(a.dossier, ref, a.seuil) else 1


if __name__ == '__main__':
    sys.exit(main())
