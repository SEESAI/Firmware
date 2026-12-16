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
4. Cube takes the square root of course accuracy. When stationary the course is undefined, so it reports $\pi$, meaning any direction.

## Notes

The node and Cube must both run this patch. If only one does, speed accuracy is wrong.

EKF2 is unaffected with the default `EKF2_GPS_P_NOISE` and `EKF2_GPS_V_NOISE`, which are larger than these accuracies. It doesn't use course accuracy.

SI2 will trust GPS more, so replay flights in SI2 before release.

Steps 2 to 4 are not fixed upstream, so they are worth raising there.
