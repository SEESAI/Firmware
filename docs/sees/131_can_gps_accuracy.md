# CAN GPS Accuracy

| | |
|---|---|
| **Status** | New for v1.17. Cherry-pick of upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389), which is in v1.18. |
| **Code** | `GnssFix2.hpp` in `src/drivers/uavcannode/Publishers/` (CAN node) |

## Summary

Our GPS is on an ARK CAN node, which sends its accuracies to the Cube in a DroneCAN `Fix2` message.

`Fix2` carries variances. The node sent the position accuracies as standard deviations, and the Cube takes the square root, so `eph` and `epv` on the Cube were $\sqrt{\sigma}$.

This patch makes the node send variances, as upstream now does.

## Why

On Yealm 2 with RTK fixed, `eph` read 0.118 m, which is $\sqrt{0.014}$. RTK fixed is typically 1–2 cm.

$\sqrt{\sigma}$ is larger than $\sigma$ below 1 m and smaller above it:

- **RTK** ($\sigma$ of a few cm): EKF2 is unaffected, because `EKF2_GPS_P_NOISE` (0.5 m) is larger. SI2 will trust GPS position more.
- **No RTK** ($\sigma$ around 1 m or more): EKF2 fuses GPS with more noise, and `EKF2_REQ_EPH`/`EKF2_REQ_EPV` work at their set values. Before, they only failed at $\sigma$ above their square (9 m and 25 m for 3 and 5). Expect GPS to be accepted later in poor sky. SI2 will trust GPS position less.

Replay flights in SI2 before release.

## Design

The node squares `eph` and `epv`. The Cube already takes the square root, so only the node needs this patch.

## Notes

Speed and course accuracy are not changed:

- **Speed accuracy:** the node sends a standard deviation where `Fix2` expects a variance, and the Cube takes no square root. The two cancel, so `s_variance_m_s` is right.
- **Course accuracy:** the Cube derives it from speed accuracy, as $\sigma_s / v^2$, and it is NaN when stationary. It carries no information beyond speed accuracy, so SI2 no longer uses it.

Both are upstream bugs, left as upstream has them.
