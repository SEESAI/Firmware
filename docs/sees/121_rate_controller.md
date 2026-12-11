# Porting PR #26's Rate Controller D Term

Our custom PX4 v1.13 (PR #26) adds the derivative of the target rate to the rate controller's D term. This gives an extra "push" during sharp changes to the target, for example hard braking.

This port brings that D term to v1.17 unchanged, in the shared rate controller `src/lib/rate_control/`.

**Notation.**

- $\omega$, $\omega_T$ current and target rate; $e = \omega_T - \omega$.
- $\tau$ normalised torque, nominally $[-1, 1]$.
- $s$ the Laplace variable: multiplying by $s$ differentiates, dividing by $s$ integrates.
- $K_p$, $K_i$, $K_d$ = `MC_ROLLRATE_K` times `MC_ROLLRATE_P`, `_I`, `_D`. Pitch is the same with `PITCH`.
- $H = \frac{\omega_h}{s + \omega_h}$ the stock D filter (`IMU_DGYRO_CUTOFF`); $F = \frac{\omega_f}{s + \omega_f}$ the PR #26 D filter (`MC_PR_D_CUTOFF`), with $\omega = 2\pi f$.

## Stock PX4

The D term is on the measurement, the drone's own rate:

$$\tau = \Big(K_p + \frac{K_i}{s}\Big)\cdot e - K_d\cdot s\,(H\cdot\omega) \tag{1}$$

Damping only on the drone's own rate makes the response to a sharp change in target sluggish.

## PR #26

PR #26 changes the D term from D on measurement to D on error, and adds a low pass $F$ on the D term:

$$\tau = \Big(K_p + \frac{K_i}{s}\Big)\cdot e + K_d\cdot F\cdot s\,(\omega_T - H\cdot\omega) \tag{2}$$

The rate error in the D term uses the low-passed rate $H\cdot\omega$, so it's the same error as in P and I, except for the filter $H$ on the measurement. Differentiating $\omega_T$ kicks when the target steps, and $F$ smooths that. The previous target starts at zero and isn't reset when rate control is re-enabled, so the first step can also kick.

The two parameters choose between (1) and (2):

- `MC_PR_D_USE_SP` = 1 gives D on error, and 0 gives D on measurement.
- `MC_PR_D_CUTOFF` sets $F$, and 0 means $F = 1$.

At their defaults (0, 0) the controller is (1), stock PX4, so fixed-wing and spacecraft, which share the rate controller, are unaffected.

## Parameter Values

Same as v1.13:

| Parameter | Value |
|---|---|
| `MC_ROLL_P`, `MC_PITCH_P` | 5.5 |
| `MC_ROLLRATE_K`, `MC_PITCHRATE_K` | 0.08 |
| `MC_ROLLRATE_P`, `MC_PITCHRATE_P` | 1.0 |
| `MC_ROLLRATE_I`, `MC_PITCHRATE_I` | 2.0 |
| `MC_ROLLRATE_D`, `MC_PITCHRATE_D` | 0.029 |
| `IMU_DGYRO_CUTOFF` | 120 Hz |
| `MC_PR_D_CUTOFF` | 20 Hz |
| `MC_PR_D_USE_SP` | 1 |

## Other Changes

- PR #26 runs the rate loop at `IMU_INTEG_RATE` (400 Hz). On v1.17, set `IMU_GYRO_RATEMAX` = 400 for the same.
- Keep `IMU_INTEG_RATE` = `IMU_GYRO_RATEMAX` = 400. $s\omega_T$ assumes a new rate setpoint every rate loop step, and the setpoint updates at `IMU_INTEG_RATE` (v1.17 default 200). If the rates differ, $s\omega_T$ alternates between twice its value and 0, adding noise at the rate loop's Nyquist frequency to the D term.
- v1.17 adds a yaw torque low pass, `MC_YAW_TQ_CUTOFF`. Set it to 0 to match v1.13, which the yaw gains were tuned for.
- PR #26 also added a drag estimator (`MC_PR_DRAG_K`). It is not ported: the fleet does not use it.
