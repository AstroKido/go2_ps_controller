# Go2 Pro controller notes and test reports

Start with the [setup and operating guide](../README.md) to flash the ESP32, wire the SBUS input and pair a controller.

## Controller setup and validation

- [How a stick movement reaches the joints](articles/motion-signal-path.md) covers the command path, button behavior and stopping measurements.
- [Hardware and SBUS audit](go2_sbus_protocol.md) covers the connector and first-installation electrical checks.
- [Steps 1–2](step1_step2_validation_report.md) document wiring, serial reception and decoded commands.
- [Steps 3A](step3a_isolated_dds_report.md) and [3B](step3b_button_actuation_report.md) cover decoded button actions and physical actuation.
- [Step 4 report](step4_safety_validation_report.md) and [test plan](step4_safety_validation_plan.md) cover disconnects, power loss and stopping in SLOW.

These reports record earlier test builds. The `v1.0.0` release transmits SBUS on boot. Keep the robot harness physically unplugged from the ESP32 during flashing, self-test and pairing.

## Startup posture investigation

[Why the Go2 Pro sometimes stood up unevenly](articles/startup-posture.md) covers the original observation, the three tight-fold trials and the proposed encoder explanation.

## Lessons for control and perception

[Notes for ESKF, MPC, system identification and perception](articles/control-and-perception.md) explains which measurements apply to future work and which assumptions need separate checks.
