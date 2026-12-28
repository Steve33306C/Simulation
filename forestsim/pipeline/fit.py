"""Measure DBH from a thin horizontal slice of trunk points."""
import numpy as np


def taubin_circle(xy):
    """Algebraic circle fit (Taubin 1991): nearly unbiased, also for part of a circle."""
    mean = xy.mean(0)
    x, y = (xy - mean).T
    z = x * x + y * y
    zm = z.mean()
    if zm == 0:
        return mean, 0.0
    m = np.column_stack([(z - zm) / (2 * np.sqrt(zm)), x, y])
    a = np.linalg.svd(m, full_matrices=False)[2][-1]
    a0 = a[0] / (2 * np.sqrt(zm))
    if abs(a0) < 1e-12:
        return mean, np.inf                 # the points lie on a straight line
    centre = -a[1:] / (2 * a0)
    return centre + mean, float(np.sqrt(centre @ centre + zm))


def tukey(res, scale, cut):
    """Weights that fall smoothly to zero for residuals beyond ``cut`` times ``scale``."""
    return np.clip(1 - (res / (cut * scale)) ** 2, 0, None) ** 2


def spread_of(res, floor):
    """Robust standard deviation (from the median absolute deviation)."""
    return max(1.4826 * float(np.median(abs(res))), floor)


def robust_circle(cfg, xy):
    """Estimator A: Taubin start, then reweighted geometric fit. Returns ``(centre, radius, spread)``."""
    centre, radius = taubin_circle(xy)
    floor, spread = cfg["pipeline.spread_floor_m"], np.inf
    x, y = xy.T.copy()
    for _ in range(cfg["pipeline.fit_iterations"]):
        if not np.isfinite(radius):
            break
        dx, dy = x - centre[0], y - centre[1]
        r = np.maximum(np.sqrt(dx * dx + dy * dy), 1e-9)
        res = r - radius
        spread = spread_of(res, floor)
        w = tukey(res, spread, cfg["pipeline.tukey_cut"])
        jac = np.stack([dx / r, dy / r, np.ones(len(r))])
        weighted = jac * w
        step = np.linalg.pinv(weighted @ jac.T, hermitian=True) @ (weighted @ res)
        centre, radius = centre + step[:2], radius + step[2]
    return centre, float(radius), float(spread)


def zone_width(cfg, dist):
    """Width of a zone (m) at range ``dist``."""
    return dist * np.radians(cfg["sensor.fov_h_deg"] / cfg["sensor.zones_h"])


def footprint_shift(cfg, dist, cos_inc, radius):
    """How far inside the bark a point lands because its zone averages over a curved surface.

    A zone of width w sees the trunk curve away on both sides, so its mean range is slightly long. The
    second-order result, measured along the surface normal, is w^2 / (24 R cos^2(incidence)).
    """
    return zone_width(cfg, dist) ** 2 / (24 * radius * np.maximum(cos_inc, cfg["pipeline.footprint_min_cos"]) ** 2)


def fully_on_trunk(cfg, xy, eye, dist, centre, radius):
    """True for zones that lie wholly on the trunk, judged from the ray and the fitted circle.

    A zone hanging over the edge is placed at its centre although only its inner part hit bark, so it
    makes the trunk look wider.
    """
    view = xy - eye
    view = view / np.maximum(np.hypot(*view.T), 1e-9)[:, None]
    rel = centre - eye
    miss = abs(rel[:, 0] * view[:, 1] - rel[:, 1] * view[:, 0])
    return miss + zone_width(cfg, dist) / 2 < radius


def undo_footprint(cfg, xy, eye, dist, centre, radius):
    """Move points out to the bark surface. ``eye`` is the sensor position for each point."""
    out = xy - centre
    out = out / np.maximum(np.hypot(*out.T), 1e-9)[:, None]
    view = eye - xy
    cos_inc = (out * view).sum(1) / np.maximum(np.hypot(*view.T), 1e-9)
    return xy + out * footprint_shift(cfg, dist, cos_inc, radius)[:, None]


def harmonic_basis(theta, count):
    """Columns 1, cos(theta), sin(theta), ..., cos(count theta), sin(count theta)."""
    k = np.arange(1, count + 1) * theta[:, None]
    return np.column_stack([np.ones(len(theta)), np.stack([np.cos(k), np.sin(k)], -1).reshape(len(theta), -1)])


def smooth_outline(cfg, xy, centre, radius):
    """Smooth closed outline r(theta) around ``centre``, following the bark but not the noise.

    Harmonics are held back slightly towards a circle, which keeps unseen parts of the trunk sensible.
    Returns harmonic coefficients.
    """
    d = xy - centre
    r, basis = np.hypot(*d.T), harmonic_basis(np.arctan2(d[:, 1], d[:, 0]), cfg["pipeline.outline_harmonics"])
    coef = np.zeros(basis.shape[1])
    coef[0] = radius
    prior = np.zeros(len(coef))             # size and centre are free
    prior[3:] = 1 / (shape_prior(cfg) * radius)
    for _ in range(cfg["pipeline.fit_iterations"]):
        res = r - basis @ coef
        spread = spread_of(res, cfg["pipeline.spread_floor_m"])
        w = np.sqrt(tukey(res, spread, cfg["pipeline.tukey_cut"]))
        a = np.vstack([basis * w[:, None], np.diag(prior * spread)])
        coef = np.linalg.lstsq(a, np.concatenate([r * w, np.zeros(len(coef))]), rcond=None)[0]
    return coef


def shape_prior(cfg):
    """Expected size of outline harmonics 2, 2, 3, 3, ... as a share of radius: finer detail is smaller."""
    k = np.arange(2, cfg["pipeline.outline_harmonics"] + 1)
    return np.repeat(cfg["pipeline.shape_prior_frac"] * (2 / k) ** 2, 2)


def outline_dbh(coef):
    """Estimator B: diameter of the circle with the same area as the outline, sqrt(4 A / pi)."""
    return float(2 * np.sqrt(coef[0] ** 2 + 0.5 * (coef[1:] ** 2).sum()))
