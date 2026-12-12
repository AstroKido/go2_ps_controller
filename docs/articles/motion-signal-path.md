# How a stick movement reaches the Go2 joints

The path has three observable boundaries. A byte count at the robot proves reception. A decoded DDS message shows what the receiver understood. A change in body state shows what the motion controller did with it. The distinction mattered twice during bring-up: once when the harness was mirrored and again when the UART was working but the robot ignored valid frames.

![DualSense, ESP32 latch, SBUS receiver and stock motion controller.](../images/signal-path.svg)

## From Bluetooth to a joint command

| Stage | What crosses the boundary | What the project observed |
| --- | --- | --- |
| DualSense → ESP32 | Bluepad32 HID reports | A 120 s run logged 37,157 reports. A separate 50 Hz scheduler sampled the latest input, applied the latch and hold-to-drive rules, and emitted 6,000 frames. [Bench audit](../go2_sbus_protocol.md) |
| ESP32 → Go2 serial port | GPIO17, inverted 100 kbit/s, 8E2, 25 bytes/frame | With the two outer pins reversed, 524 transmitted frames produced zero received bytes. After correction, 521 frames accounted for exactly 13,025 bytes on `/dev/ttyS0`, with zero UART errors. [Steps 1–2](../step1_step2_validation_report.md) |
| `sbus_handle` → DDS domain 0 | Stick axes on `rt/wirelesscontroller`, discrete actions on `rt/api/sport/request` | Step 2 counted 104 nonzero and 13 return-to-zero stick messages. Step 3A identified BalanceStand, StandUp, StandDown and Damp requests with the sport controller inactive. [Isolated decoder report](../step3a_isolated_dds_report.md) |
| DDS → `ai_sport` → `basic_service` | The stock motion controller (`sport_runner`) produces `rt/lowcmd`; the actuator bridge returns joint/IMU feedback on `rt/lowstate` | With sport control active, Damp changed mode 9 to 7 and reported body height fell from 0.3110 m to 0.0685 m. `rt/sportmodestate` provided the motion-level observation. [Physical actuation report](../step3b_button_actuation_report.md) |

Releasing the stock motion mode stopped the observed low-command and sport-state publishers. The actuator bridge still published LowState, and the SBUS service still decoded input. That separation let the project compare requested actions with decoded actions before enabling physical actuation. It also explains why a robot can have healthy telemetry and an idle motion controller at the same time.

## How the decoder interprets a valid frame

The inspected receiver started in 8-channel mode and selected 16-channel decoding when CH14 and CH15 were both nonzero. It gated forwarding until BalanceStand. An early build put CH5 high during the unlock pulse. Serial accounting looked perfect, yet forwarding stayed locked. The corrected mapping held CH5 at midpoint while CH13 rose from center. In the default profile, CH1–CH4 then represented turn, pitch, forward and strafe. [Receiver analysis and Step 2 measurements](../step1_step2_validation_report.md)

Two other auxiliary channels had consequences the button names alone could not predict:

- **CH8 carries one posture toggle.** The receiver tracks which request comes next. App commands and automatic standing can change the physical posture independently. A press can therefore issue StandUp to an already-standing robot. StandUp can leave the robot standing in mode 6, with walking locked until BalanceStand. This is why the released firmware exposes a single toggle and the guide asks the operator to watch the result. [Isolated actions](../step3a_isolated_dds_report.md) · [Release mapping](../../go2_sbus_mapper.h)
- **Gear and action channels interact.** A high idle CH9 could select Dance1 when CH6 changed gear. Keeping CH9 centered at 992 eliminated unintended action requests in the isolated run. Background polling continued. In particular, request ID 1002 on the obstacle-avoidance service meant a status query; on the sport service it meant BalanceStand. Interpret the topic and identifier together. [Step 3A event classification](../step3a_isolated_dds_report.md)

The release mapper also assigns D-pad Left/Right, Triangle and Square to auxiliary actions. The physical button report covers the controls in the user guide. Treat those other buttons as potentially active while armed; their firmware action names alone do not establish the resulting robot behavior. [Button logic](../../ps_mapper.h) · [Physical button trials](../step3b_button_actuation_report.md)

The Unitree app reaches the sport layer through its WebRTC bridge. The SBUS decoder emits a final zero when the sticks return to center, then suppresses repeated zeros. This accounted for the observed handoff to the app while the bridge was idle. It does not establish priority between two active operators. [Release handoff observations](https://github.com/AstroKido/go2_ps_controller/blob/78fb4e763ba53fbb90523d6950494ba73ea02240/README.md#representative-quantitative-hardware-validation-results)

## Three different ways motion input can stop

| Input event | Receiver or robot observation |
| --- | --- |
| Cross while walking in SLOW | The ESP32 zeroed the axes. Speed fell to a sustained ≤0.03 m/s after 789.7 ms in this run. |
| Stale HID with the ESP32 powered | Detection took 88.39 ms. The sport Damp request appeared at 102.1 ms from injection. The bridge latched after recovery. |
| ESP32 lost power while stationary | UART traffic ceased. No Damp request appeared. The Go2 remained standing in mode 9. Behavior during moving power loss remains unmeasured. |

The inspected decoder ignores the SBUS lost-frame and failsafe bits. The ESP32 therefore sends a separate damping pulse when it detects stale input or disconnects while powered. It cannot send that pulse after losing power. DDS request time, body-mode transition and physical stopping time measure different events. For scale, in the moving Circle trial the request arrived after 121 ms and the mode changed about 292 ms **after the request**. These are individual observations, not stopping-time guarantees. [Step 4 safety measurements](../step4_safety_validation_report.md) · [Original validation plan](../step4_safety_validation_plan.md)

[Back to the user guide](../../README.md)
