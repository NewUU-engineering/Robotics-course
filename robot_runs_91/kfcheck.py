"""python kfcheck.py run [run ...]: summary of Lab 12 robot logs (logs/kf_<run>.txt)."""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
W = [(0, 0), (.5, 0), (.5, .5), (.5, 1), (0, 1), (0, .5), (.5, .5), (1.2, 0), (1.2, .5), (1.2, 1)]
for name in sys.argv[1:]:
    p = Path(__file__).parent / "logs" / f"kf_{name}.txt"
    h = dict(w.split("=") for w in p.open().readline()[1:].split() if "=" in w)
    d = pd.read_csv(p, comment="#"); e = d.iloc[-1]; run = d[(d.pL != 0) | (d.pR != 0)]; g = d.t.diff()
    r, B, RF = float(h["r"]), float(h["B"]), float(h["RF"])
    odo = np.degrees((d.theta_r * RF - d.theta_l) * np.pi / 180 * r / B)
    lag = np.degrees(d.z - d.course); ins = (d.innov.abs() <= 2 * np.sqrt(d.S))[1:]
    # best available pose: gyro heading with the true radius
    dl, dr = d.theta_l.diff().fillna(0) * np.pi / 180 * r, d.theta_r.diff().fillna(0) * np.pi / 180 * r
    zm = (d.z + d.z.shift().fillna(0)) / 2; X, Y = ((dl + dr) / 2 * np.cos(zm)).sum(), ((dl + dr) / 2 * np.sin(zm)).sum()
    print(f"{name}: k2={h['k2']} QMODE={h['QMODE']} RF={h['RF']} rows {len(d)} drive {run.t.iloc[-1]/1000:.1f} s  max loop {g.max():.0f} ms")
    print(f"  end estimate {100*e.x:.1f} {100*e.y:.1f} cm, heading {np.degrees(e.course)-360:.1f} | gyro + true radius {100*X:.1f} {100*Y:.1f} cm")
    print(f"  heading: odometry-gyro max {(odo-np.degrees(d.z)).abs().max():.1f}, gyro-EKF lag max {lag.abs().max():.1f} mean {lag.abs().mean():.1f} end {lag.iloc[-1]:.1f} deg")
    print(f"  innovations inside {100*ins.mean():.1f} %, max {np.degrees(d.innov.abs().max()):.1f} deg; K after 5 s {d.K[d.t>5000].iloc[0]:.4f}, end {e.K:.4f}")
    print("  closest to markers cm", [float(round(100*np.hypot(d.x[d.k.isin([i, i+1])]-W[i][0], d.y[d.k.isin([i, i+1])]-W[i][1]).min(), 1)) for i in range(1, 10)])
