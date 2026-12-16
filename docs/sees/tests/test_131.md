**Test ID** | 131
--|--
**PR** | [131](https://github.com/SEESAI/Firmware/pull/131) (cherry-pick of upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389))
**Requirement** | With the GPS on an ARK CAN node, `eph` and `epv` in `sensor_gps` on the Cube are the position accuracies the GPS reports.
**Test lane** | HITL (bench)

**Background**
- The node sent standard deviations where `Fix2` expects variances, so `eph` and `epv` were $\sqrt{\sigma}$. See [131_can_gps_accuracy.md](../131_can_gps_accuracy.md).

**Test Method**
- Bench rig: Cube Orange and ARK CAN node with its GPS, as on Yealm, with the antenna outside.
- Flash the node (`ark_cannode_default`) with `v1.17.0-dev`.
- In QGC, open Analyze Tools > MAVLink Console and run `listener sensor_gps` a few times. Note `eph`, `epv` and `s_variance_m_s`.
- Flash the node with this branch and repeat in the same place. The Cube does not need reflashing.

**Pass criteria**

Check | Expected
--|--
`eph`, `epv`, after | About `eph`, `epv` before, squared.
`s_variance_m_s`, after | About the same as before.

**Results**

Not yet run.
