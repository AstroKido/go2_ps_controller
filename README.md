# GoSafe

Use a PS5 DualSense to drive a Unitree Go2 Pro. GoSafe runs on an ESP32 and sends stick movements and button presses to the robot’s SBUS input.

![DualSense to ESP32 over Bluetooth, then SBUS to the Go2 receiver and DDS to stock motion control.](docs/images/signal-path.svg)

> **Keep an independent stop within reach.** Keep the Unitree remote or app ready and robot power accessible. When the ESP32 lost power in a stationary test, the Go2 stayed standing. Allow stopping distance even with a working bridge. [Stopping and power-loss measurements](docs/step4_safety_validation_report.md)

## What you need

![Verified build: Go2 Pro with a populated rear SBUS header, ESP32 DevKitC WROOM-32D, PS5 DualSense and a three-position JST GH 1.25 mm cable.](docs/images/hardware.svg)

Check that your Go2 Pro has the pictured header. Use a WROOM-32D DevKitC for DualSense Bluetooth Classic. You also need a USB **data** cable, computer, multimeter and separate 5 V USB supply. The project used computer USB. Standalone power-bank operation remains unverified. [Hardware audit](docs/go2_sbus_protocol.md) · [Bluepad32 controller compatibility](https://github.com/ricardoquesada/bluepad32/blob/main/docs/FAQ.md)

## Flash and pair with the robot disconnected

1. **Physically unplug the Go2 harness before connecting USB or flashing.** Release `v1.0.0` transmits SBUS as soon as the ESP32 boots. Earlier reports used a dry-run build.
2. Install [Arduino CLI](https://arduino.github.io/arduino-cli/latest/installation/). Connect the ESP32 by USB and run:

   ```sh
   git clone https://github.com/AstroKido/go2_ps_controller.git
   cd go2_ps_controller
   arduino-cli board list
   ```

3. Replace `PORT` below with the ESP32 port from the list (for example, `COM5` or `/dev/cu.usbserial-0001`). The first build downloads the toolchain specified by the [Bluepad32 4.1.0 profile](sketch.yaml).

   ```sh
   arduino-cli compile --profile esp32_devkitc_bluepad32 --upload -p PORT .
   arduino-cli monitor -p PORT --config baudrate=115200
   ```

4. Enter `status`. With the controller off, look for `v1.0.0-gosafe` and `DISCONNECTED_FAILSAFE`. Enter `selftest` and check for 17 passes. With the DualSense off and unplugged, hold **Create + PS** until the light flashes. After pairing, expect a red light and `ESTOP_LATCHED`. Leave it latched. Disconnect USB power before wiring.

## Wire the receiver

![Looking into the robot socket with yellow power on the left and Ethernet on the right: 1 NC, 2 GND, 3 SBUS. Looking into the matching plug with its latch still below: 3 SBUS, 2 GND, 1 NC.](docs/images/pinout.svg)

With the Go2 **off**, open the rear handle cover. Match the yellow socket and Ethernet jack to the drawing. Trace the plug contacts to the loose leads with a meter. Wire colors vary, and a center-ground check alone cannot distinguish the two outer pins. If the landmarks differ, stop before connecting. [Go2 Pro connector photographs](https://note.com/tsux_com/n/n366ca375c405) · [JST GH housing](https://www.jst-mfg.com/product/index.php?lang=2&series=105)

![Separate USB power to ESP32. GPIO17 through a recommended 220 ohm series resistor to Go2 pin 3. GND to pin 2. Leave pin 1 open.](docs/images/wiring.svg)

Confirm pin 2 has continuity to Go2 ground (under 1 Ω with power off). For first installation, complete the [voltage and logic checks in Step A](docs/go2_sbus_protocol.md#step-a--electrical--pinout-verification-esp32-disconnected-from-robot) with the ESP32 disconnected. Power down before mating. Remove any GPIO17–GPIO16 loopback jumper. Connect **GND → 2** and **GPIO17/TX2 → 3**. Leave **1 empty**. Never power the ESP32 from this header.

## Drive, stop and shut down

![DualSense front view with the movement, posture, gear, arming and stop controls annotated.](docs/images/controller.svg)

1. **Prepare.** With robot power off, fold all four shins against the thighs and tuck the hips. Clear hands before boot. For first use, charge the robot to at least 30% and secure it on a stand with all feet clear and a 2 m perimeter. Power the Go2 and the USB bridge, connect the controller and observe it latched for 10 seconds. Use the independent stop if anything moves unexpectedly.
2. **Arm.** Center both sticks and release the shoulders and stop buttons. Tap **Options** once (red → amber, disarmed), then again (armed, blue for SLOW). The second press requests BalanceStand and **can stand the robot up**.
3. **Drive in SLOW.** On clear, level ground, hold **L1** and move the left stick to walk or strafe. The right stick turns left/right and commands pitch up/down. Release L1 to zero the sticks. **R1 alone** cycles SLOW → NORMAL → SPORT. Dynamic stopping was measured in SLOW.
4. **Stop.** **Cross** commands zero speed while held. Release L1 and center the sticks before releasing Cross. **Circle** or **L1 + R1** requests damping and latches the bridge. The body can settle to the ground. Reconnection requires the two arming presses again.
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
