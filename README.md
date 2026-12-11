# GoSafe

Use a PS5 DualSense to drive a Unitree Go2 Pro. GoSafe runs on an ESP32 and sends stick movements and button presses to the robot’s SBUS input.

[Flash and pair](#flash-and-pair-with-the-robot-disconnected) · [Pinout and wiring](#wire-the-receiver) · [Controls](#drive-stop-and-shut-down)

![DualSense to ESP32 over Bluetooth, then SBUS to the Go2 receiver and DDS to stock motion control.](docs/images/signal-path.svg)

> **Keep an independent stop within reach.** Keep the Unitree remote or app ready and robot power accessible. When the ESP32 lost power in a stationary test, the Go2 stayed standing. Allow stopping distance even with a working bridge. [Stopping and power-loss measurements](docs/step4_safety_validation_report.md)

## What you need

![Verified build: Go2 Pro with a populated rear SBUS header, ESP32 DevKitC WROOM-32D, PS5 DualSense and a three-position JST GH 1.25 mm cable.](docs/images/hardware.svg)

Check under the Go2 Pro’s rear handle for the three-pin JST GH header (1.25 mm pitch). Use a WROOM-32D DevKitC for DualSense Bluetooth Classic. You also need a USB **data** cable, computer, multimeter and separate 5 V USB supply. The project used computer USB. Standalone power-bank operation remains unverified. [Hardware audit](docs/go2_sbus_protocol.md) · [Bluepad32 controller compatibility](https://github.com/ricardoquesada/bluepad32/blob/main/docs/FAQ.md)

## Flash and pair with the robot disconnected

**Unplug the Go2 harness from the ESP32.** Keep it unplugged through flashing, self-test and pairing. Release `v1.0.0` sends SBUS as soon as the ESP32 boots. Earlier reports used a dry-run build.

1. **Get the sketch on your computer.** Install [Arduino CLI](https://docs.arduino.cc/arduino-cli/installation) and extract the [v1.0.0 source ZIP](https://github.com/AstroKido/go2_ps_controller/archive/refs/tags/v1.0.0.zip). Rename the folder containing `go2_ps_controller.ino` to `go2_ps_controller`. Open a terminal **in that folder**. An existing Git checkout already has the right folder name.
2. **Find your USB port.** Run `arduino-cli board list`, connect the ESP32 with a USB data cable, then run it again. Use the port that appeared, such as `COM5` on Windows, `/dev/cu.usbserial-0001` on macOS or `/dev/ttyUSB0` on Linux.
3. **Flash the ESP32.** Replace `PORT` in both commands below with your port. Run the first command and wait for the upload to finish. The [default sketch profile](sketch.yaml) selects Bluepad32 4.1.0 and downloads the toolchain on first use.

```sh
arduino-cli compile -u -p PORT
```

4. **Open the serial monitor.** Run this in the same folder. The profile sets 115200 baud.

```sh
arduino-cli monitor -p PORT
```

5. **Check before wiring.** With the DualSense off, type `status` in the monitor and press Enter. Look for `v1.0.0-gosafe` and `DISCONNECTED_FAILSAFE`. Enter `selftest` and wait for **17 passed, 0 failed**. If either check fails, leave the robot disconnected.
6. **Pair the DualSense.** With its USB cable unplugged and its light off, hold **Create** (left of the touchpad) and **PS** (logo below it) until the light bar flashes. When it turns red, enter `status` and confirm `ESTOP_LATCHED`. Leave it latched. Exit the monitor with **Ctrl+C** and unplug ESP32 USB power before wiring.

## Wire the receiver

With the Go2 **off**, open the rear handle cover. Identify the white three-pin socket by the **yellow power socket on its left** and **Ethernet jack on its right**. If the landmarks differ, stop before connecting. [Go2 Pro connector photographs](https://note.com/tsux_com/n/n366ca375c405) · [JST GH housing](https://www.jst-mfg.com/product/index.php?lang=2&series=105)

![Go2 socket and loose cable plug viewed from the contact side, with the latch below both rows.](docs/images/pinout.svg)

- **Looking into the robot socket**, with the latch recess below the pins, the order from left to right is **1 unused · 2 ground · 3 signal**.
- **Looking into the loose plug**, with the latch below and wires pointing away from you, the order from left to right is **3 signal · 2 ground · 1 unused**. Looking at the wire-entry side reverses that order. Trace each contact to its lead with a meter. Wire colors vary.

![Separate USB power goes to the ESP32. Only common ground and the TX2 signal connect to the Go2.](docs/images/wiring.svg)

With power off, confirm pin 2 measures under 1 Ω to Go2 ground. Complete the [voltage and logic checks in Step A](docs/go2_sbus_protocol.md#step-a--electrical--pinout-verification-esp32-disconnected-from-robot) with the ESP32 disconnected. Power down before mating. Remove any GPIO17–GPIO16 loopback jumper. Connect **GND → pin 2** and **GPIO17/TX2 → pin 3** (220 Ω in series recommended). Leave **pin 1 empty**. Power the ESP32 separately through USB.

## Drive, stop and shut down

![Front of the DualSense. L1 enables the sticks, R1 alone changes gear, Cross holds zero speed, and Circle or L1 + R1 latches damping.](docs/images/controller.svg)

1. **Prepare.** With robot power off, fold all four shins against the thighs and tuck the hips. Clear hands before boot. For first use, charge the robot to at least 30% and secure it on a stand with all feet clear and a 2 m perimeter. Power the Go2 and the USB bridge, connect the controller and observe it latched for 10 seconds. Use the independent stop if anything moves unexpectedly.
2. **Arm.** Center both sticks and release the shoulders and stop buttons. Tap **Options** (right of the touchpad) once (red → amber, disarmed), then again (armed, blue for SLOW). The second press requests BalanceStand and **can stand the robot up**.
3. **Drive in SLOW.** On clear, level ground, hold **L1** and move the left stick to walk or strafe. The right stick turns left/right and commands pitch up/down. Release L1 to zero the sticks. **R1 alone** cycles SLOW → NORMAL → SPORT. Dynamic stopping was measured in SLOW.
4. **Stop.** **Cross (×, bottom face button)** commands zero speed while held. Release L1 and center the sticks before releasing Cross. **Circle (○, right face button)** or **L1 + R1** requests damping and latches the bridge. The body can settle to the ground. Reconnection requires the two arming presses again.
5. **Rest.** While armed and stationary, tap **D-pad Up** once and observe. It alternates StandUp and StandDown. Confirm the robot has lowered into StandDown before disarming with **Options** and powering off. Avoid power-cycling from splayed damping. Fold the legs with power off before the next cold boot.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| No USB port or pairing | Use a data cable. For Bluetooth, check `status`, enable discovery with `pair on`, then repeat Create + PS with the controller off. |
| Red light after reconnect | Expected latch. Center both sticks, release all buttons and follow the arming sequence. |
| Standing but ignores the sticks | StandUp can leave walking locked. From **armed**, release L1, center the sticks and tap Options to disarm, wait a second, then tap Options for BalanceStand. |
| Bridge transmits but Go2 ignores it | Stop and power down. Confirm socket orientation, common ground and the TX2 lead. Check for swapped outer pins. |
| Robot rises unevenly | Use the independent stop/damping, power off and refold all four legs before rebooting. Keep clear of energized joints. |

## Engineering articles

- [Why a Go2 Pro can rise unevenly after a cold boot](docs/articles/startup-posture.md)
- [How a stick movement reaches the Go2 joints](docs/articles/motion-signal-path.md)
- [What the bridge measurements imply for ESKF, MPC, SysID and perception](docs/articles/control-and-perception.md)

The [validation reports and test plan](docs/) record the original builds, procedures and results.
