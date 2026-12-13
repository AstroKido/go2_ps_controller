# How to drive a Unitree Go2 Pro with a PS5 controller

Pair a DualSense with an ESP32 and run two wires from the ESP32 to the Go2 Pro’s SBUS input. The ESP32 reads the sticks and buttons. The Go2’s stock motion controller still handles walking and posture. You only flash the ESP32.

[What you need](#what-you-need) · [Flash and pair](#flash-and-pair-with-the-robot-disconnected) · [Pinout and wiring](#wire-the-receiver) · [First drive and stop](#drive-stop-and-shut-down)

> **Keep an independent stop within reach.** Keep the Unitree remote or app ready and robot power accessible. When the ESP32 lost power in a stationary test, the Go2 stayed standing. Allow stopping distance even with a working bridge. [Stopping and power-loss measurements](docs/step4_safety_validation_report.md)

## What you need

![Verified build: Go2 Pro with a populated rear SBUS header, ESP32 DevKitC WROOM-32D, PS5 DualSense and a three-position JST GH 1.25 mm cable.](docs/images/hardware.svg)

- **Go2 Pro** with a populated three-pin SBUS socket under the rear handle. Match yours to the [socket drawing](#wire-the-receiver).
- **ESP32 DevKitC with WROOM-32D** and a **JST GH three-pin pigtail** (1.25 mm pitch).
- **PS5 DualSense**. The steps below are based on the setup tested with this controller.
- **Computer, USB data cable, multimeter and separate 5 V USB supply.** The recorded tests used computer USB. Standalone power-bank operation remains unverified. [Hardware audit](docs/go2_sbus_protocol.md)

Photos of the installed hardware and a short demo video will follow once the ESP32 power supply is finalized and the 3D-printed mount is fitted.

## Flash and pair with the robot disconnected

**Unplug the Go2 harness from the ESP32.** Keep it unplugged through flashing, self-test and pairing. Release `v1.0.1` sends SBUS as soon as the ESP32 boots. Earlier reports used a dry-run build.

1. **Get the sketch on your computer.** Install [Arduino CLI](https://docs.arduino.cc/arduino-cli/installation) and extract the [v1.0.1 source ZIP](https://github.com/AstroKido/go2_ps_controller/archive/refs/tags/v1.0.1.zip). Rename the folder containing `go2_ps_controller.ino` to `go2_ps_controller`. Open a terminal **in that folder**. An existing Git checkout already has the right folder name.
2. **Find your USB port.** Run `arduino-cli board list`, connect the ESP32 with a USB data cable, then run it again. Use the port that appeared, such as `COM5` on Windows, `/dev/cu.usbserial-0001` on macOS or `/dev/ttyUSB0` on Linux.
3. **Flash the ESP32.** Replace `PORT` in both commands below with your port. Run the upload command and wait for it to finish. The [default sketch profile](sketch.yaml) selects Bluepad32 4.1.0 and downloads the toolchain on first use.

   `arduino-cli compile -u -p PORT`

4. **Open the serial monitor.** Run this in the same folder. The profile sets 115200 baud.

   `arduino-cli monitor -p PORT`

5. **Check before wiring.** With the DualSense off, type `status` in the monitor and press Enter. Confirm the firmware line contains `v1.0.1` and the state is `DISCONNECTED_FAILSAFE`. Enter `selftest` and wait for **17 passed, 0 failed**. If either check fails, leave the robot disconnected.
6. **Pair the DualSense.** With its USB cable unplugged and lights off, hold **PS + Circle** (multi-device Slot 2, keeping Slot 1 **PS + Triangle** for a PS5 console) for **>5 seconds** until the light bar double-flashes rapidly; older DualSense firmware uses **PS + Create**. Once connected, enter `status` and confirm `ESTOP_LATCHED` (onboard ESP32 LED: slow heartbeat = disconnected, **double-blink** = pairing recovery, fast blink = `ESTOP_LATCHED`, solid ON = armed). To switch back from PS5 later, hold **PS + Circle** for ~3–5 seconds. Exit the monitor with **Ctrl+C** and unplug ESP32 USB power before wiring.

## Wire the receiver

With the Go2 **off**, open the rear handle cover. Identify the white three-pin socket by the **yellow power socket on its left** and **Ethernet jack on its right**. If the landmarks differ, stop before connecting. [Go2 Pro connector photographs](https://note.com/tsux_com/n/n366ca375c405) · [JST GH housing](https://www.jst-mfg.com/product/index.php?lang=2&series=105)

![Go2 socket and loose cable plug viewed from the contact side, with the latch below both rows.](docs/images/pinout.svg)

- **Looking into the robot socket**, with the latch recess below the pins, the order from left to right is **1 unused · 2 ground · 3 signal**.
- **Looking into the loose plug**, with the latch below and wires pointing away from you, the order from left to right is **3 signal · 2 ground · 1 unused**. Looking at the wire-entry side reverses that order. Trace each contact to its lead with a meter. Wire colors vary.

![Separate USB power goes to the ESP32. Only common ground and the TX2 signal connect to the Go2.](docs/images/wiring.svg)

With power off, confirm pin 2 measures under 1 Ω to Go2 ground. Complete the [voltage and logic checks in Step A](docs/go2_sbus_protocol.md#step-a--electrical--pinout-verification-esp32-disconnected-from-robot) with the ESP32 disconnected. Power down before mating. Remove any GPIO17–GPIO16 loopback jumper. Connect **GND → pin 2** and **GPIO17/TX2 → pin 3** (220 Ω in series recommended). Leave **pin 1 empty**. Power the ESP32 separately through USB.

## Drive, stop and shut down

![Front of the DualSense. L1 enables the sticks, R1 alone changes gear, Cross holds zero speed, and Circle or L1 + R1 latches damping.](docs/images/controller.svg)

1. **Prepare.** With robot power off, fold all four shins against the thighs and tuck the hips. Clear hands before boot. For first use, charge the robot to at least 30% and secure it on a stand with all feet clear and a 2 m perimeter. Power the Go2 and the USB bridge, connect the controller and observe it latched for 10 seconds. Use the independent stop if anything moves unexpectedly. After the stand check, power the robot off before moving it to clear, level ground. Repeat the folded startup there.
2. **Arm.** Center both sticks and release the shoulders and stop buttons. Tap **Options** (right of the touchpad) once (red → amber, disarmed), then again (armed, blue for SLOW). The second press requests BalanceStand and **can stand the robot up**.
3. **Drive in SLOW.** Hold **L1** and move the left stick to walk or strafe. The right stick turns left/right and commands pitch up/down. Release L1 to zero the sticks. **R1 alone** cycles SLOW → NORMAL → SPORT. Dynamic stopping was measured in SLOW.
4. **Stop.** **Cross (×, bottom face button)** commands zero speed while held. Release L1 and center the sticks before releasing Cross. **Circle (○, right face button)** or **L1 + R1** requests damping and latches the bridge. The body can settle to the ground. Reconnection requires the two arming presses again.
5. **Rest.** While armed and stationary, tap **D-pad Up** once and observe. It alternates StandUp and StandDown. Confirm the robot has lowered into StandDown before disarming with **Options** and powering off. Avoid power-cycling from splayed damping. Fold the legs with power off before the next cold boot.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| No USB port | Try a known data cable and a direct USB port, then rerun `arduino-cli board list`. |
| Controller keeps flashing | After PS5 use, switch to the ESP32 slot by holding **PS + Circle** (~3–5 s). For standalone recovery without a computer, hold the ESP32 **BOOT** button (`GPIO0`) for **3 seconds** (after boot, not during reset) until the onboard LED **double-blinks** (clears stale keys and restarts discovery), then power off the DualSense and hold **PS + Circle** (>5 s) or **PS + Create**. |
| Red light after reconnect | Expected latch. Center both sticks, release all buttons and follow the arming sequence. |
| Standing but ignores the sticks | StandUp can leave walking locked. From **armed**, release L1, center the sticks and tap Options to disarm, wait a second, then tap Options for BalanceStand. |
| Bridge transmits but Go2 ignores it | Stop and power down. Confirm socket orientation, common ground and the TX2 lead. Check for swapped outer pins. |
| Robot rises unevenly | Use the independent stop/damping, power off and refold all four legs before rebooting. Keep clear of energized joints. |

## How the controller reaches the robot

![DualSense to ESP32 over Bluetooth, then SBUS to the Go2 receiver and DDS to stock motion control.](docs/images/signal-path.svg)

The two-wire link carries commands into the Go2. Use the Unitree app or the robot’s own telemetry to see its state. [Motion signal path](docs/articles/motion-signal-path.md) · [Wiring and test reports](docs/README.md#controller-setup-and-validation)

## A startup issue found during testing

The Go2 sometimes stood up unevenly after power-on. It stood normally in all three recorded boots after the legs were folded tightly. The notes explain how the encoder could pick the wrong joint angle at startup and what the captures can establish. [Startup posture investigation](docs/articles/startup-posture.md)

## Notes for future control and perception work

The same measurements suggest where a custom controller, state estimator or perception stack needs its own checks for joint angles, command timeouts and sensor timestamps. [Lessons for ESKF, MPC, system identification and perception](docs/articles/control-and-perception.md)
