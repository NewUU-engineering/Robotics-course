"""python t4check.py run: the hand turn at E in a Lab 12 T4 log."""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
d = pd.read_csv(Path(__file__).parent / "logs" / f"kf_{sys.argv[1]}.txt", comment="#")
h = (Path(__file__).parent / "logs" / f"kf_{sys.argv[1]}.txt").open().readline()
r, B = 0.042, 0.194
z, c = np.degrees(d.z), np.degrees(d.course)
g = z - np.degrees((d.theta_r - d.theta_l) * np.pi / 180 * r / B)      # rotation the wheels did not make
s = 2 * np.degrees(np.sqrt(d.S)); t = d.t / 1000
i0 = d.index[d.k == 5][0]; i1 = d.index[(d.index > i0 + 5) & ((d.pL != 0) | (d.pR != 0))][0]
p = slice(i0, i1 - 1)
print(f"pause {t[i0]:.1f}..{t[i1]:.1f} s; hand turn in the pause {g[i1-1]-g[i0+6]:+.1f} deg (gyro minus wheels)")
mv = np.flatnonzero((np.abs(g - g[i0 + 6]) > 2) & (d.index > i0 + 6) & (d.index < i1))
if len(mv):
    print(f"  first moved {t[mv[0]]-t[i0]:.1f} s after arrival, last motion {t[p][np.abs(d.gyro[p])>3000].max()-t[i0]:.1f} s")
print(f"  inside 2 sqrt(S) in the pause {100*(d.innov.abs() <= 2*np.sqrt(d.S))[p].mean():.0f} %, lag when it drives on {z[i1]-c[i1]:.1f} deg")
big = t[(d.index >= i0) & ((z - c).abs() > 2)]
print(f"  max lag {(z-c)[d.index>=i0].abs().max():.1f} deg; lag stays under 2 deg from t = {big.max() if len(big) else t[i0]:.1f} s")
print(f"  other sudden jumps (hand/slip) outside the pause, >8 deg in 0.5 s:", [(round(t[k], 1), round(g[k + 8] - g[k], 0)) for k in range(0, len(d) - 8, 8) if abs(g[k + 8] - g[k]) > 8 and not i0 - 8 <= k <= i1])
print(pd.DataFrame(dict(t=t, gyro_rate=d.gyro / 1000, z=z, ekf=c, lag=z - c, two_sqrtS=s, K=d.K, k=d.k, pL=d.pL, pR=d.pR, x=d.x, y=d.y))[(d.index >= i0) & (t < t[i1] + 6)].iloc[::7].round(2).to_string())
