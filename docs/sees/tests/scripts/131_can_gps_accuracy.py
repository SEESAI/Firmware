#!/usr/bin/env python3
"""Test 131: CAN GPS accuracies in sensor_gps on the Cube, before and after the patch.

Usage: 131_can_gps_accuracy.py before.ulg after.ulg
Needs pyulog and numpy. Uses sensor_gps instance 0.
"""
import sys

import numpy as np
from pyulog import ULog


def load(path):
    gps = next(d for d in ULog(path, ["sensor_gps"]).data_list if d.multi_id == 0).data
    speed = np.hypot(gps["vel_n_m_s"], gps["vel_e_m_s"])
    return gps, speed


def check(name, ok, value):
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {value}")
    return ok


before, _ = load(sys.argv[1])
after, speed = load(sys.argv[2])
fields = ["eph", "epv", "s_variance_m_s", "c_variance_rad"]

print(f"before: NaN c_variance_rad in {np.isnan(before['c_variance_rad']).sum()} of {len(before['c_variance_rad'])} samples")

results = []
nans = {f: int(np.isnan(after[f]).sum()) for f in fields}
results.append(check("NaN samples after", sum(nans.values()) == 0, nans))

still = after["c_variance_rad"][speed == 0]
results.append(check("c_variance_rad at rest == pi", len(still) > 0 and np.allclose(still, np.pi),
                     f"{len(still)} samples, values {np.unique(still)[:5]}"))

moving = speed > 0.5
ratio = after["c_variance_rad"][moving] * speed[moving] / after["s_variance_m_s"][moving]
results.append(check("c_variance_rad * speed / s_variance_m_s above 0.5 m/s",
                     moving.sum() > 0 and np.all(np.abs(ratio - 1) < 0.05),
                     f"{moving.sum()} samples, range {ratio.min():.3f} to {ratio.max():.3f}" if moving.sum() else "no samples"))

for f in ["eph", "epv"]:
    b, a = np.nanmedian(before[f]) ** 2, np.nanmedian(after[f])
    results.append(check(f"median {f} after vs before squared", abs(a / b - 1) < 0.2, f"{a:.4f} vs {b:.4f}"))

b, a = np.nanmedian(before["s_variance_m_s"]), np.nanmedian(after["s_variance_m_s"])
results.append(check("median s_variance_m_s after vs before", abs(a / b - 1) < 0.2, f"{a:.4f} vs {b:.4f}"))

sys.exit(0 if all(results) else 1)
