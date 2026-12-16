# CAN GPS Accuracy

| | |
|---|---|
| **Status** | New for v1.17. The bug is also in v1.13 and upstream v1.18. |
| **Code** | `GnssFix2.hpp` in `src/drivers/uavcannode/Publishers/` (CAN node), `process_fixx()` in `src/drivers/uavcan/sensors/gnss.cpp` (Cube) |

## Summary

Our GPS is on an ARK CAN node, which sends its accuracies to the Cube in a DroneCAN `Fix2` message.

`Fix2` carries variances. The node sends standard deviations, and the Cube treats them as variances. So the accuracies the Cube and SI2 get are wrong, and course accuracy is NaN whenever the drone is stationary.

This patch makes the node send variances and the Cube turn them back into standard deviations.

## Why

$\sigma$ is the accuracy the GPS reports, and $v$ the horizontal speed.

Field on the Cube | Should be | Was
--|--|--
`eph`, `epv` | $\sigma$ | $\sqrt{\sigma}$
`s_variance_m_s` | $\sigma_s$ | $\sigma_s$ (two mistakes cancel)
`c_variance_rad` | $\sigma_s / v$ | $\sigma_s / v^2$, NaN at $v = 0$

For example, on Yealm 2 with RTK fixed, `eph` read 0.118 m, which is $\sqrt{0.014}$. RTK fixed is typically 1–2 cm.

## Design

1. Node sends `eph` and `epv` squared. Cherry-picked from upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389), which is in v1.18.
2. Node sends speed accuracy squared.
3. Cube takes the square root of speed accuracy.
4. Cube takes the square root of course accuracy, capped at $\pi$ (any direction). Near or at zero speed the course is undefined, so it reports $\pi$.

## Notes

The node and Cube must both run this patch. If only one does, speed accuracy is wrong.

$\sqrt{\sigma}$ is larger than $\sigma$ below 1 m and smaller above it, so the effect depends on the fix:

- **RTK** ($\sigma$ of a few cm): EKF2 is unaffected, because `EKF2_GPS_P_NOISE` (0.5 m) is larger. SI2 will trust GPS more.
- **No RTK** ($\sigma$ around 1 m or more): EKF2 fuses GPS with more noise, and `EKF2_REQ_EPH`/`EKF2_REQ_EPV` work at their intended values. Before, they only failed at $\sigma$ above their square (9 m and 25 m for 3 and 5). Expect GPS to be accepted later in poor sky. SI2 will trust GPS less.

Replay flights in SI2 before release.

`Fix2` sends 16-bit floats, so after squaring, speed accuracy can't exceed about 256 m/s. A no-fix value is still rejected.

Steps 2 to 4 are not fixed upstream, so they are worth raising there.
