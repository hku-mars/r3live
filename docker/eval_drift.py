#!/usr/bin/env python3
"""End-to-start drift of a closed-loop sequence (start and end at the same physical spot), as in
R3LIVE paper Sec. VI-B/C: translation |p_end - p_start| and rotation angle of R_start^T R_end.
usage: eval_drift.py <name> <traj.tum> [bag_duration_s]"""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

name, path = sys.argv[1], sys.argv[2]
dur = float(sys.argv[3]) if len(sys.argv) > 3 else None
d = np.loadtxt(path, ndmin=2)
if d.shape[0] < 10:
    print(f'[eval] {name}: only {d.shape[0]} poses -> FAIL')
    sys.exit(1)
d = d[np.argsort(d[:, 0])]
p = d[:, 1:4]
length = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
r0, r1 = R.from_quat(d[0, 4:8]), R.from_quat(d[-1, 4:8])
dt = np.linalg.norm(p[-1] - p[0])
dr = np.degrees(np.linalg.norm((r0.inv() * r1).as_rotvec()))  # scipy 1.3: no .magnitude()
span = d[-1, 0] - d[0, 0]
ok = np.all(np.isfinite(p)) and (dur is None or span > 0.9 * dur - 10)
print(f'[eval] {name}: poses={len(d)} span={span:.1f}s length={length:.1f}m '
      f'max_dist_from_start={np.linalg.norm(p - p[0], axis=1).max():.1f}m '
      f'drift_trans={dt * 100:.2f}cm drift_rot={dr:.2f}deg ({100 * dt / max(length, 1e-9):.3f}% of length)'
      f' {"OK" if ok else "INCOMPLETE"}')
sys.exit(0 if ok else 1)
