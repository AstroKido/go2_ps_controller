# Engineering lessons for future control and perception

GoSafe provides a measured input path and a record of how the stock Go2 responded. An error-state Kalman filter (ESKF), model predictive controller (MPC), system identification (SysID) model and perception stack each need information that this path does not measure. The design implications below are proposals for those systems. The project validated the bridge and stock controller.

## ESKF: establish the joint frame before trusting a foot constraint

A leg-odometry update treats a planted foot as approximately stationary. It uses measured joint angles to locate the foot relative to the trunk and a Jacobian to turn joint rates into foot velocity. A one-sector calf error would shift the angle by about 0.518 rad. Both the computed foot position and the Jacobian would then be wrong, even if the encoder packets were timely and the reported motor errors were zero. A filter could interpret the resulting residual as slip, trunk motion or IMU bias. [Startup observations and sector model](startup-posture.md)

**Design implication.** At initialization, compare the leg geometry against an independently known resting posture, left/right symmetry and IMU gravity direction. During stance, examine each foot’s residual individually before enabling its contact update. Agreement between commanded and measured joint angles is insufficient when both share a startup offset. Persistent disagreement merits a rejected initialization or contact constraint, with the raw values retained for diagnosis.

## MPC: identify who owns the command and who can stop it

The isolated experiments observed zero `rt/lowcmd` publishers while both LowState and decoded SBUS requests continued. A replacement controller could consume those requests, but the stock motion controller that normally acts on Damp was absent. There is also no continuous operator heartbeat on the stick topic: centered sticks produce one zero, then silence. Losing ESP32 power produced silence as well. [Isolated reception](../step1_step2_validation_report.md) · [Physical power-loss case](../step4_safety_validation_report.md)

**Design implication.** Before enabling joint commands, establish a single publisher and an explicit handoff back to stock control. Give stop requests priority in the active command owner. Define separate freshness checks for input, estimator state and commanded torque. A healthy stationary joystick and a failed receiver can look identical to a listener on the joystick topic alone. An independent liveness signal and stop path must be part of that design.

The stock stand ramp (1.340 s, reported gains 80 and 1) describes one startup behavior. Choosing MPC constraints or fallback gains requires the actual operating posture, contact state, actuator limits and measured delay. Likewise, the reported Python capture rate of roughly 220–350 Hz under multi-topic load describes the observer. Determine sample age, interarrival jitter and missed deadlines on the intended control runtime before choosing its update rate. [Release timing notes](https://github.com/AstroKido/go2_ps_controller/blob/78fb4e763ba53fbb90523d6950494ba73ea02240/README.md#control-systems-eskf-mpc-sysid-custom-locomotion)

## SysID: record which input the plant actually received

The controller applies a dead zone, nonlinear stick shaping, gear scaling and a slew limit before serial transmission. The robot adds its own deadband and quantization before the stock walking controller generates joint targets. Regressing body speed directly against stick displacement would fold these stages, contact transitions and actuator dynamics into the same fitted delay or friction coefficient. The speed printed by the ESP32 is a command reference. The stopping report used robot state for the measured response. [Input shaping](../../ps_mapper.h) · [Receiver decoding](../step1_step2_validation_report.md) · [Stopping measurements](../step4_safety_validation_report.md)

**Design implication.** For a high-level walking model, align decoded inputs with measured body motion and retain the gear, mode and contact conditions. For a joint model, retain the synchronized joint targets, gains, position, velocity and available torque estimate. Separate saturation, heating and changes in contact from the intervals used to fit friction or inertia. A gearbox ratio constrains kinematics; it does not identify those dynamic parameters. Record startup posture with each dataset so a sector jump does not become a fitted joint bias.

## Perception: align time, frames and authority

LowState has an MCU tick. Sport state carries seconds and nanoseconds. A camera exposure, a LiDAR scan and the time a subscriber receives either message are different events. If their offset is unknown, projecting a foot or a point cloud into the trunk frame during a turn can make a clock error look like a rotated sensor mount. A stationary alignment alone will miss this ambiguity. The release investigation records separate sensor and motion services. A running service does not establish the quality or freshness of its timestamps. [Release perception notes](https://github.com/AstroKido/go2_ps_controller/blob/78fb4e763ba53fbb90523d6950494ba73ea02240/README.md#perception--state-estimation-integration)

**Design implication.** Preserve acquisition and receive timestamps, estimate clock offset and drift, and document the camera, LiDAR and IMU transforms into a common trunk frame. Check the gravity direction and axis signs before interpreting a map residual. Give each planner command an expiry and a single owner, including when stock obstacle avoidance is present. If localization goes stale, the command owner needs an explicit degraded behavior and a deliberate return to motion. The bridge measurements supply neither synchronization accuracy nor a validated timeout for that new stack.

[Back to the user guide](../../README.md)
