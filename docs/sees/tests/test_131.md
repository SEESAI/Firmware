**Test ID** | 131
--|--
**PR** | [131](https://github.com/SEESAI/Firmware/pull/131) (includes upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389))
**Requirement** | With the GPS on an ARK CAN node, `sensor_gps` on the Cube holds the accuracies the GPS reports, as standard deviations. Course accuracy is `s_variance_m_s` / speed, capped at $\pi$, never NaN.
**Test lane** | HITL (bench)

**Background**
- The node sent standard deviations where `Fix2` expects variances. See [131_can_gps_accuracy.md](../131_can_gps_accuracy.md).

**Test Method**
- Bench rig: Cube Orange and ARK CAN node with its GPS, as on Yealm, with the antenna outside.
- Flash the node (`ark_cannode_default`) and the Cube (`cubepilot_cubeorange_default`) with `v1.17.0-dev`.
- In QGC, open Analyze Tools > MAVLink Console. Keep the rig still and run `listener sensor_gps` a few times. Note `eph`, `epv`, `s_variance_m_s`, `vel_m_s` and `c_variance_rad`.
- Carry the antenna at walking pace and repeat.
- Flash the node and the Cube with this branch and repeat both.

Still, `vel_m_s` is a few cm/s rather than exactly 0, so course accuracy is large but rarely NaN.

**Pass criteria**

Check | Expected
--|--
`c_variance_rad`, before | About `s_variance_m_s` / `vel_m_s`², the bug. Hundreds of radians when still.
`c_variance_rad`, after | About `s_variance_m_s` / `vel_m_s`, but never above 3.1416. So 3.1416 when still.
`eph`, `epv`, after | About `eph`, `epv` before, squared.
`s_variance_m_s`, after | About the same as before.

**Results**

Not yet run.
