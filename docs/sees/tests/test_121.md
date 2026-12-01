**Test ID** | 121
--|--
**PR** | [121](https://github.com/SEESAI/Firmware/pull/121) (port of v1.13 [#26](https://github.com/SEESAI/Firmware/pull/26))
**Requirement** | v1.17 with the PR #26 D term handles like v1.13, and with the default params the rate controller is unchanged from stock PX4
**Test lane** | Unit + FW

**Background**
- PR #26 adds an extra push to the rate controller when the target changes sharply, for example when braking hard.
- It changes the rate controller's D term from D on measurement to D on error, with a low pass filter on the D term. The port is the same code as v1.13. See [121_rate_controller.md](../121_rate_controller.md).

**Test Method**

Unit test
- Run `make tests TESTFILTER=rate_control`.

Flight test (Whitby, same pilot, same session, QGC only)
- In QGC *Parameters*, set the values from the [parameter table](../121_rate_controller.md#parameter-values) and the [other changes](../121_rate_controller.md#other-changes).
- In QGC *Analyze Tools > MAVLink Inspector*, chart `ATTITUDE` roll, pitch, rollspeed and pitchspeed, and `SERVO_OUTPUT_RAW` for the motors.
- Hover check on v1.17 before any hard manoeuvres.
- Fly the same manoeuvres on v1.13 and v1.17, including a few hard brakes (full stick for about 3 s, then release). Screenshot the charts for each brake.

**Pass criteria**
- Unit tests pass.
- Pilot reports the handling feels similar on both versions.
- After each brake, roll and pitch settle with no more overshoot or wobble than on v1.13.
- Motor outputs are no closer to their limits than on v1.13.

**Results**

Not yet run.

Check | v1.13 | v1.17 | Result
--|--|--|--
Unit tests | n/a | |
Handling (pilot) | | |
Settling after brakes | | |
Motor outputs | | |
