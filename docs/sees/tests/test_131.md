**Test ID** | 131
--|--
**PR** | [131](https://github.com/SEESAI/Firmware/pull/131) (includes upstream [PX4#26389](https://github.com/PX4/PX4-Autopilot/pull/26389))
**Requirement** | With a GPS on an ARK CAN node, `sensor_gps` on the Cube holds the 1σ accuracies the GPS reports: `eph`, `epv` and `s_variance_m_s` as sent by the u-blox, and `c_variance_rad` = `s_variance_m_s` / horizontal speed, or $\pi$ when stationary. None is ever NaN.
**Test lane** | HITL (bench)

**Background**
- The node sends standard deviations where DroneCAN `Fix2` expects variances, and the Cube reads them back as variances. `eph`/`epv` arrive as $\sqrt{\sigma}$ and course accuracy as $\sigma_s / v^2$, NaN when stationary. See [can_gps_accuracy.md](../can_gps_accuracy.md).

**Test Method**
- Bench rig: Cube Orange and ARK CAN node with its u-blox F9P, as on Yealm. Antenna outside with a clear sky; RTK is not needed.
- Flash the node and the Cube with `v1.17.0-dev` (before). Build targets `ark_cannode_default` and `cubepilot_cubeorange_default`.
- On the Cube, `logger on`. Leave the rig still for 2 min, then carry the antenna at walking pace for 2 min. `logger off`.
- Flash the node and the Cube with this branch (after) and repeat in the same place.
- Run [`scripts/131_can_gps_accuracy.py`](./scripts/131_can_gps_accuracy.py) `before.ulg after.ulg`.

**Pass criteria**

Check | Expected
--|--
NaN in `eph`, `epv`, `s_variance_m_s`, `c_variance_rad`, after | 0 samples.
`c_variance_rad` when horizontal speed is 0, after | $\pi$ on every sample.
`c_variance_rad` × speed / `s_variance_m_s` above 0.5 m/s, after | 1 (0.95–1.05; `Fix2` sends float16).
Median `eph`, `epv` after vs median before squared | Equal within 20 %: before was $\sqrt{\sigma}$. Both logs in the same place, so the u-blox accuracy is similar.
Median `s_variance_m_s`, after vs before | Equal within 20 %: unchanged.

The script also counts NaN `c_variance_rad` in the before log. Expect some while stationary, which shows the test exercises the fault.

**Results**

Not yet run.

Not covered here:
- **SI2:** the effect on SI2's GPS EKF needs a replay in SeesInterface2. See *Effect on consumers* in [can_gps_accuracy.md](../can_gps_accuracy.md).
- **Mixed versions:** a node and Cube on different versions give wrong speed accuracy. See *Release together* in [can_gps_accuracy.md](../can_gps_accuracy.md).
