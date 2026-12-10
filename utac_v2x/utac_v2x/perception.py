from dataclasses import dataclass

import numpy as np

try:
    from scipy import ndimage
except ImportError:
    ndimage = None


@dataclass
class PerceptionParams:
    x_min: float = 0.5
    x_max: float = 30.0
    y_half: float = 5.0
    ground_method: str = 'percentile'   # 'percentile' | 'ransac'
    ground_pct: float = 2.0
    ransac_dist: float = 0.10
    ransac_iters: int = 200
    ransac_max_tilt_deg: float = 15.0
    h_min: float = 0.30
    h_max: float = 2.50
    cell: float = 0.20
    min_points: int = 8
    max_objects: int = 20
    corridor_half: float = 1.0


# 1. CropBox en x / y
def crop(x, y, z, p):
    m = (x > p.x_min) & (x < p.x_max) & (np.abs(y) < p.y_half)
    return x[m], y[m], z[m]


# 2a. RANSAC : plan du sol
def ransac_plane(pts, p, rng, n_score=4000):
    n = len(pts)
    if n < 3:
        return None
    score = pts if n <= n_score else pts[rng.choice(n, n_score, replace=False)]
    cos_min = np.cos(np.radians(p.ransac_max_tilt_deg))
    best, best_cnt = None, -1
    for _ in range(p.ransac_iters):
        p0, p1, p2 = pts[rng.choice(n, 3, replace=False)]
        nrm = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(nrm)
        if norm < 1e-6:
            continue                      # 3 points alignes
        nrm = nrm / norm
        if nrm[2] < 0:
            nrm = -nrm                    # normale vers le haut
        if nrm[2] < cos_min:
            continue                      # trop incline : mur, voiture...
        d = -float(nrm @ p0)
        cnt = int(np.count_nonzero(np.abs(score @ nrm + d) < p.ransac_dist))
        if cnt > best_cnt:
            best, best_cnt = (nrm, d), cnt
    return best


# 2b. hauteur de chaque point au-dessus du sol
def height_above_ground(x, y, z, p, rng):
    if p.ground_method == 'ransac':
        pts = np.column_stack((x, y, z))
        low = pts[z < np.percentile(z, 30)]       # candidats : points bas
        plane = ransac_plane(low, p, rng)
        if plane is not None:
            nrm, d = plane
            tilt = float(np.degrees(np.arccos(nrm[2])))
            return pts @ nrm + d, {'method': 'ransac', 'z0': round(-d / nrm[2], 2),
                                   'tilt_deg': round(tilt, 1)}
    ground = float(np.percentile(z, p.ground_pct))   # percentile (ou repli)
    return z - ground, {'method': 'percentile', 'z0': round(ground, 2), 'tilt_deg': 0.0}


# 3. clustering sur grille 2D
def label_grid(occ):
    if ndimage is not None:
        return ndimage.label(occ, structure=np.ones((3, 3), dtype=int))
    lab = np.zeros(occ.shape, dtype=np.int32)
    n = 0
    h, w = occ.shape
    for i, j in zip(*np.nonzero(occ)):
        if lab[i, j]:
            continue
        n += 1
        lab[i, j] = n
        stack = [(i, j)]
        while stack:
            a, b = stack.pop()
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    u, v = a + da, b + db
                    if 0 <= u < h and 0 <= v < w and occ[u, v] and not lab[u, v]:
                        lab[u, v] = n
                        stack.append((u, v))
    return lab, n


def cluster(x, y, hgt, p):
    if x.size == 0:
        return []
    shape = (int((p.x_max - p.x_min) / p.cell) + 1, int(2 * p.y_half / p.cell) + 1)
    ix = np.clip(((x - p.x_min) / p.cell).astype(np.int32), 0, shape[0] - 1)
    iy = np.clip(((y + p.y_half) / p.cell).astype(np.int32), 0, shape[1] - 1)
    occ = np.zeros(shape, dtype=bool)
    occ[ix, iy] = True
    lab, n = label_grid(occ)
    pl = lab[ix, iy]
    objects = []
    for k in range(1, n + 1):
        m = pl == k
        if m.sum() < p.min_points:
            continue
        cx, cy, ch = x[m], y[m], hgt[m]
        in_corr = np.abs(cy) < p.corridor_half
        objects.append({
            'x': round(float(cx.mean()), 2), 'y': round(float(cy.mean()), 2),
            'l': round(float(cx.max() - cx.min()), 2),
            'w': round(float(cy.max() - cy.min()), 2),
            'h': round(float(ch.max()), 2),
            'dist': round(float(np.hypot(cx, cy).min()), 2),
            'front': round(float(cx[in_corr].min()), 2) if in_corr.any() else None,
            'n': int(m.sum()),
        })
    objects.sort(key=lambda o: o['dist'])
    objects = objects[:p.max_objects]
    for i, o in enumerate(objects):
        o['id'] = i
    return objects


# pipeline complet : crop -> sol -> cluster
def detect(x, y, z, p, rng):
    x, y, z = crop(x, y, z, p)
    if x.size == 0:
        return [], {'method': p.ground_method, 'z0': None, 'tilt_deg': None}
    hgt, ground = height_above_ground(x, y, z, p, rng)
    keep = (hgt > p.h_min) & (hgt < p.h_max)
    return cluster(x[keep], y[keep], hgt[keep], p), ground
