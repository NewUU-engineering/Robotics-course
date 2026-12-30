"""Reference corner extraction + EKF SLAM from 15_Mapping/README.md (sections 4-5). Units: cm, rad, s."""
import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _split(p, i, j, out):
    a, b = p[i], p[j]
    chord = b - a
    n = np.hypot(*chord)
    if j - i < 2 or n == 0:
        out.append((i, j))
        return
    q = p[i:j + 1] - a
    dist = np.abs(chord[0] * q[:, 1] - chord[1] * q[:, 0]) / n
    k = int(dist.argmax())
    if dist[k] > 3 and 0 < k < j - i:
        _split(p, i, i + k, out)
        _split(p, i + k, j, out)
    else:
        out.append((i, j))


def _line(p):
    m = p.mean(0)
    d = p - m
    sxx, syy, sxy = (d[:, 0] ** 2).sum(), (d[:, 1] ** 2).sum(), (d[:, 0] * d[:, 1]).sum()
    alpha = 0.5 * np.arctan2(-2 * sxy, syy - sxx)
    rho = m @ [np.cos(alpha), np.sin(alpha)]
    if rho < 0:
        rho, alpha = -rho, alpha + np.pi
    return alpha, rho


def _fits(p):
    alpha, rho = _line(p)
    return np.abs(p @ [np.cos(alpha), np.sin(alpha)] - rho).max() <= 3


def extract_corners(scan, angles):
    """Return corners as (r, phi, s) in the lidar frame."""
    ok = (scan > 0) & (scan <= 300)
    d, phi = scan[ok], angles[ok]
    if len(d) < 6:
        return []
    p = np.c_[d * np.cos(phi), d * np.sin(phi)]
    gap = np.hypot(*(np.roll(p, -1, 0) - p).T)
    start = int((gap - (8 + 0.07 * d)).argmax()) + 1
    p, d, gap = np.roll(p, -start, 0), np.roll(d, -start), np.roll(gap, -start)
    breaks = np.flatnonzero(gap > 8 + 0.07 * d)
    segments, first = [], 0
    for last in list(breaks) + [len(p) - 1]:
        if last > first:
            pieces = []
            _split(p, first, int(last), pieces)
            merged = [pieces[0]]
            for i, j in pieces[1:]:
                if _fits(p[merged[-1][0]:j + 1]):
                    merged[-1] = (merged[-1][0], j)
                else:
                    merged.append((i, j))
            segments += merged
        first = int(last) + 1
    segments = [(i, j) for i, j in segments if j > i and np.hypot(*(p[j] - p[i])) >= 15]
    corners = []
    for k, (i1, j1) in enumerate(segments):
        i2, j2 = segments[(k + 1) % len(segments)]
        (a1, r1), (a2, r2) = _line(p[i1:j1 + 1]), _line(p[i2:j2 + 1])
        det = np.sin(a2 - a1)
        if abs(det) < np.sin(np.radians(70)):
            continue
        c = np.array([r1 * np.sin(a2) - r2 * np.sin(a1), r2 * np.cos(a1) - r1 * np.cos(a2)]) / det
        rc = np.hypot(*c)
        if max(np.hypot(*(p[j1] - c)), np.hypot(*(p[i2] - c))) > 10 + 0.1 * rc:
            continue
        middle = (p[i1:j1 + 1].mean(0) + p[i2:j2 + 1].mean(0)) / 2
        corners.append((rc, np.arctan2(c[1], c[0]), 1.0 if rc < np.hypot(*middle) else -1.0))
    return corners


def run_ekf_slam(scans, v, w, dt, plan, direction, lidar_x, step=5):
    """plan: (N, 2) corner positions, used only to name corners. direction: +1/-1 beam order."""
    n = len(plan)
    size = 3 + 3 * n
    mu = np.zeros(size)
    sigma = np.diag(np.r_[np.zeros(3), np.full(3 * n, 1e6)])
    q = np.diag([2.0 ** 2, np.radians(2) ** 2, 0.1 ** 2])
    angles = direction * np.radians(np.arange(180) * 2)
    seen = np.zeros(n, bool)
    traj, matched, extracted, scans_used = np.zeros((len(v), 3)), 0, 0, 0
    for k in range(len(v)):
        th, move, turn = mu[2], v[k] * dt[k], w[k] * dt[k]
        mid = th + turn / 2
        g = np.eye(3)
        g[0, 2], g[1, 2] = -move * np.sin(mid), move * np.cos(mid)
        mu[0] += move * np.cos(mid)
        mu[1] += move * np.sin(mid)
        mu[2] = th + turn
        sigma[:3, :] = g @ sigma[:3, :]
        sigma[:, :3] = sigma[:, :3] @ g.T
        sigma[:3, :3] += np.diag([(0.05 * move) ** 2, (0.05 * move) ** 2, (0.02 * turn) ** 2 + 1e-7])
        if k % step == 0:
            corners = extract_corners(scans[k], angles)
            extracted += len(corners)
            scans_used += 1
            for r, phi, s in corners:
                # sensor offset: express the corner from the robot centre
                xr, yr = lidar_x + r * np.cos(phi), r * np.sin(phi)
                r, phi = np.hypot(xr, yr), np.arctan2(yr, xr)
                world = mu[:2] + r * np.array([np.cos(phi + mu[2]), np.sin(phi + mu[2])])
                dist = np.hypot(*(plan - world).T)
                j = int(dist.argmin())
                if dist[j] > 30:
                    continue
                matched += 1
                m = 3 + 3 * j
                if not seen[j]:
                    mu[m:m + 3] = *world, s
                    seen[j] = True
                dx, dy = mu[m] - mu[0], mu[m + 1] - mu[1]
                sq = dx * dx + dy * dy
                root = np.sqrt(sq)
                h = np.zeros((3, size))
                h[0, [0, 1, m, m + 1]] = np.array([-dx, -dy, dx, dy]) / root
                h[1, [0, 1, 2, m, m + 1]] = np.array([dy, -dx, -sq, -dy, dx]) / sq
                h[2, m + 2] = 1
                innov = np.array([r - root, wrap(phi - np.arctan2(dy, dx) + mu[2]), s - mu[m + 2]])
                ph = sigma @ h.T
                gain = ph @ np.linalg.inv(h @ ph + q)
                mu += gain @ innov
                sigma -= gain @ ph.T
        traj[k] = mu[:3]
    error = np.hypot(*(mu[3:].reshape(n, 3)[seen, :2] - plan[seen]).T)
    return {"trajectory": traj, "seen": int(seen.sum()), "matched": matched,
            "corners_per_scan": extracted / max(scans_used, 1),
            "corner_rms_cm": float(np.sqrt((error ** 2).mean())) if len(error) else None}
