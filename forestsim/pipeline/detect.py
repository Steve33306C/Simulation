"""Find trunks as compact, round clusters of points seen from above. No ground truth is used."""
import numpy as np
from sklearn.cluster import DBSCAN

from .fit import robust_circle


def cluster_xy(cfg, xy):
    """DBSCAN on occupied grid cells. Returns a cluster number per point, -1 for stray points."""
    if len(xy) == 0:
        return np.zeros(0, int)
    cell = np.floor(xy / cfg["pipeline.cluster_cell_m"]).astype(np.int64)
    low = cell.min(0)
    width = int(cell[:, 1].max() - low[1]) + 1
    keys, inverse = np.unique((cell[:, 0] - low[0]) * width + cell[:, 1] - low[1], return_inverse=True)
    cells = np.column_stack(np.divmod(keys, width)) + low
    labels = DBSCAN(eps=cfg["pipeline.cluster_eps_m"], min_samples=cfg["pipeline.cluster_min_cells"]).fit_predict(
        cells * cfg["pipeline.cluster_cell_m"])
    return labels[inverse]


def arc_coverage(cfg, xy, centre):
    """Degrees of the trunk's outline seen, counting only bins with enough points."""
    step = cfg["metrics.arc_bin_deg"]
    angle = np.degrees(np.arctan2(*(xy - centre).T[::-1])) % 360
    return float(step * (np.bincount((angle // step).astype(int)) >= cfg["metrics.arc_min_points"]).sum())


def trunk_candidates(cfg, xy):
    """Clusters whose size and shape fit a trunk: list of ``(centre, radius, member mask)``."""
    found = []
    labels = cluster_xy(cfg, xy)
    for k in range(labels.max() + 1 if len(labels) else 0):
        mine = labels == k
        if mine.sum() < cfg["pipeline.trunk_min_points"]:
            continue
        centre, radius, spread = robust_circle(cfg, xy[mine])
        ok = cfg["pipeline.trunk_min_radius_m"] <= radius <= cfg["pipeline.trunk_max_radius_m"]
        if ok and spread <= cfg["pipeline.trunk_max_spread_m"]:
            found.append((centre, radius, mine))
    return found
