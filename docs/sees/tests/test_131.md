**Test ID** | 131
--|--
**PR** | [131](https://github.com/SEESAI/Firmware/pull/131) (includes upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389))
**Requirement** | With the GPS on an ARK CAN node, `sensor_gps` on the Cube holds the accuracies the GPS reports, as standard deviations. Course accuracy is `s_variance_m_s` / speed, or $\pi$ when stationary, never NaN.
**Test lane** | HITL (bench)

**Background**
- The node sent standard deviations where `Fix2` expects variances. See [131_can_gps_accuracy.md](../131_can_gps_accuracy.md).

**Test Method**
- Bench rig: Cube Orange and ARK CAN node with its GPS, as on Yealm, with the antenna outside.
- Flash the node (`ark_cannode_default`) and the Cube (`cubepilot_cubeorange_default`) with `v1.17.0-dev`.
- In QGC, open Analyze Tools > MAVLink Console and run `listener sensor_gps`. Note `eph`, `s_variance_m_s` and `c_variance_rad`.
- Flash the node and the Cube with this branch and repeat, keeping the rig still.
- Carry the antenna at walking pace and run `listener sensor_gps` a few times. Note `vel_m_s`, `s_variance_m_s` and `c_variance_rad`.

**Pass criteria**

Check | Expected
--|--
`c_variance_rad`, still, before | `nan` (shows the bug).
`c_variance_rad`, still, after | 3.1416.
`eph`, after | About `eph` before, squared.
`s_variance_m_s`, after | About the same as before.
`c_variance_rad`, walking, after | About `s_variance_m_s` / `vel_m_s`.

**Results**

Not yet run.
