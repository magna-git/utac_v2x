"""Compare les essais V2X : python3 compare_runs.py [dossier]"""
import csv
import glob
import os
import sys

import numpy as np

folder = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/utac_v2x_logs')
files = sorted(glob.glob(os.path.join(folder, '*.csv')))
if not files:
    sys.exit(f'aucun CSV dans {folder}')

head = (f'{"essai":<32}{"duree s":>8}{"CPM recus":>11}{"pertes CPM":>11}'
        f'{"DENM":>9}{"interv. moy ms":>15}{"gigue ms":>9}{"p95 ms":>8}'
        f'{"max trou ms":>12}{"kbit/s":>8}')
print(head)
print('-' * len(head))
for path in files:
    rows = list(csv.DictReader(open(path)))
    if not rows:
        continue
    t = np.array([float(r['t_recv']) for r in rows])
    duree = t.max() - t.min()
    out = {}
    for kind in ('CPM', 'DENM'):
        seq = np.array([int(r['seq']) for r in rows if r['type'] == kind])
        out[kind] = (len(seq), seq.max() - seq.min() + 1 if len(seq) else 0)
    t_cpm = np.sort(np.array([float(r['t_recv']) for r in rows if r['type'] == 'CPM']))
    gaps = np.diff(t_cpm) * 1000 if len(t_cpm) > 1 else np.array([np.nan])
    kbps = sum(int(r['bytes']) for r in rows) * 8 / 1000 / duree if duree else 0
    rc, ec = out['CPM']
    rd, ed = out['DENM']
    print(f'{os.path.basename(path)[:31]:<32}{duree:>8.0f}{rc:>11}'
          f'{100 * (1 - rc / ec) if ec else 0:>10.2f}%{f"{rd}/{ed}":>9}'
          f'{gaps.mean():>15.1f}{gaps.std():>9.1f}{np.percentile(gaps, 95):>8.1f}'
          f'{gaps.max():>12.0f}{kbps:>8.1f}')
