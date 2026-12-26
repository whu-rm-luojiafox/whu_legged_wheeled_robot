# Chassis model tools

Build commands and architecture: [project README](../../README.md).

| Path | Purpose |
| --- | --- |
| `motion_csv.py` | Export ordinary driving and fault history in chronological order |
| `startup_csv.py` | Export the independent startup and recovery history |
| `model/export_fixed_leg_model.m` | Export the fixed-leg continuous/discrete model |
| `model/generated/` | Exported model data |
| `mpc/generate_solver.py` | Generate MPC parameters and runtime adaptations |
| `mpc/requirements.txt` | Dependencies for the offline parameter generator |

Run `python tests/run.py` from the firmware project root for host regressions.
The supported firmware presets are `chassis` and `gimbal`.

## Driving history

The chassis stores up to 160 recent samples in `chassis_motion_trace`. Ordinary sampling
uses a minimum interval of 10 ms. Fault changes and collision transitions can trigger
extra samples. A critical feedback trip freezes the buffer on the trip sample.
Set `freeze` to 1 before capturing a running trace, dump the complete structure
(19,852 bytes), then set it to 0 to resume. Export from the project root with
`python tools/chassis/motion_csv.py motion.bin motion.csv`.

The CSV includes time, operator commands, references, odometry, contact, yaw rate,
attitude, wheel torque contributions, capped requests, measured currents and health
flags. Wheel requests do not confirm CAN delivery. The drive status nibbles are
ordered from joint 1 in the least significant nibble to joint 4 in the most significant.
The two ground bits are left and right. Radial force residuals compare joint feedback
with the previous request using the previous Jacobian. They are diagnostic only,
and are NaN if the mapping or samples are missing. Correlate them with the contact
flags before drawing conclusions about unloading or slip.

The MPC algorithm source is retained for reference and parameter generation; it
is not connected to the vehicle control loop. Its existing fixed-leg model uses
0.24 m legs, a 4 ms sample period, 10 states and 4 inputs.

The motion entry point is `chassis_motion_update()` in
`src/chassis/module/motion/chassis_motion.c`. Control flow and tuning are documented in
[the chassis guide](../../docs/chassis-control.md).
