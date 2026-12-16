# CAN GPS Accuracy

| | |
|---|---|
| **Status** | New for v1.17. Present unchanged in v1.13, v1.17.0 and upstream v1.18.0. |
| **Code** | `GnssFix2::BroadcastAnything()` in `src/drivers/uavcannode/Publishers/GnssFix2.hpp` (on the CAN node), `UavcanGnssBridge::process_fixx()` in `src/drivers/uavcan/sensors/gnss.cpp` (on the Cube) |

## Summary

Our GPS is a u-blox F9P on an ARK CAN node, which runs PX4 firmware built from this repo. The node sends the fix to the Cube in a DroneCAN `Fix2` message.

`sensor_gps` holds accuracies as standard deviations (1σ) on both ends: `eph`, `epv` in m, `s_variance_m_s` in m/s and `c_variance_rad` in rad, despite the names.

`Fix2.covariance` holds variances (m², (m/s)²). The node sends standard deviations in it, and the Cube reads them back as variances, so the accuracies reaching the Cube and SI2 are wrong. Course accuracy is NaN whenever the drone is stationary.

This patch makes both ends match the `Fix2` definition.

## Why

$\sigma_h$, $\sigma_v$, $\sigma_s$ are the u-blox's horizontal, vertical and speed accuracies, and $v$ the horizontal speed:

`sensor_gps` on the Cube | Should be | Is | Effect
--|--|--|--
`eph`, `epv` | $\sigma_h$, $\sigma_v$ | $\sqrt{\sigma_h}$, $\sqrt{\sigma_v}$ | RTK fixed 1.4 cm reads as 12 cm
`s_variance_m_s` | $\sigma_s$ | $\sigma_s$ | Correct only because both ends mislabel it
`c_variance_rad` | $\sigma_s / v$ | $\sigma_s / v^2$ | Too large below 1 m/s, too small above. 0/0 = NaN at $v = 0$

Seen on Yealm 2, 2026-09-25, RTK fixed throughout: `eph` is 0.118 m on almost every sample, which is $\sqrt{0.014}$. SI2 logged a NaN course accuracy warning in 47 drone sessions from July to December 2026, across Yealm 1 to 9, every time with the drone stationary.

Upstream fixed `eph`/`epv` on the node in [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389) (2026-01-30, in v1.18.0, not in v1.17.0). The speed and course errors are not reported or fixed upstream as of v1.18.0.

## Design

### 1. Node: send position variances

Cherry-pick of upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389): `eph*eph`, `eph*eph`, `epv*epv`.

The Cube already takes the square root, so this part is correct on its own.

### 2. Node: send velocity variance

Send `s_variance_m_s * s_variance_m_s` in the three velocity slots.

### 3. Cube: speed accuracy is the square root

`s_variance_m_s` = $\sqrt{\max(\text{vel\_cov}_{nn}, \text{vel\_cov}_{ee}, \text{vel\_cov}_{dd})}$.

### 4. Cube: course accuracy is the square root, and $\pi$ when stationary

The existing Jacobian gives the course variance, $\sigma_s^2 / v^2$ for a diagonal covariance. Take its square root, $\sigma_s / v$.

At $v = 0$ the course is undefined, so report $\pi$, which a consumer reads as "any direction". This keeps the field a valid standard deviation, unlike NaN or the −1 used for "no covariance".

## Release together

Steps 2 and 3 must ship together: the node and Cube must both run this patch.

Node | Cube | `s_variance_m_s` on the Cube | `c_variance_rad` on the Cube
--|--|--|--
Old | Old | $\sigma_s$ | $\sigma_s / v^2$, NaN at rest
New | New | $\sigma_s$ | $\sigma_s / v$, $\pi$ at rest
Old | New | $\sqrt{\sigma_s}$, **wrong** | $\sqrt{\sigma_s} / v$, **wrong**
New | Old | $\sigma_s^2$, **wrong** | $\sigma_s^2 / v^2$, **wrong**

A CAN GPS that already follows the `Fix2` definition, such as one running ArduPilot's AP_Periph, is only correct with the new Cube.

## Effect on consumers

- **EKF2:** no change with default parameters. It uses $\max(\sigma_h, \texttt{EKF2\_GPS\_P\_NOISE} = 0.5\,\text{m})$ and $\max(\sigma_s, \texttt{EKF2\_GPS\_V\_NOISE} = 0.3\,\text{m/s})$, and does not use course accuracy. Check the fleet's `EKF2_GPS_*` values before release.
- **`SEES_GPS_RAW`:** the stream copies `sensor_gps` and is not changed. Its `speed_accuracy`, `course_accuracy`, `horiz_accuracy` and `vert_accuracy` now carry the 1σ values its definition describes.
- **SI2:** its GPS EKF now gets smaller position and slow-speed velocity uncertainties, so it trusts GPS more. Replay flights before release, and add an entry to `Notes/ReplayDataHistory.md` in SeesInterface2.

## Not done

- The node does not forward the u-blox's own course accuracy (`headAcc`); `Fix2` has no field for it. The Cube still derives course accuracy from speed accuracy.
- Raise steps 2 to 4 upstream: v1.18.0 has the same code.
