# ECE 385 Final Project: FPGA Vision-Tracking Turret

An OV7670 camera feeds a hardware vision pipeline on the Urbana board (Spartan-7 xc7s50csga324-1).
The FPGA finds a colored target and draws a HUD over the live video on HDMI.
It aims the turret with pan and tilt servos, then fires foam darts with flywheels and a stepper-motor pusher.
There is no soft processor: everything runs in SystemVerilog logic.

## Features
- **Camera:** 320x240 capture at 15 fps (OV7670, RGB565, configured over SCCB).
- **HDMI output:** the live image with a box around the target, a crosshair and a status display.
- **Color detection:** red, green, blue or dark, selected with switches. Skin-tone rejection for red.
- **Moving-target lock-on:** red objects that sit still are ignored. The tracker acquires something that moves, then follows only a window around it, so other red objects can't pull it away.
- **Aiming:** proportional pan and tilt servo control, once per frame.
- **Auto-fire:** after locking on, the flywheels spin up and the stepper pushes one dart (180°, one direction). Then the turret reloads.
- **Test mode:** each motor can be exercised on its own.

## Repository layout
| Path | Contents |
|---|---|
| `src/` | All design sources; the top module is `cam_test_top` |
| `src/hdmi_tx/` | HDMI transmitter (RealDigital) |
| `constraints/` | Pin and clock constraints for the Urbana board |
| `sim/` | Testbenches: tracker lock-on (`tb_tracker_lock`), stepper (`tb_stepper`) |
| `bitstream/` | Prebuilt bitstream of this exact code |
| `build.tcl` | Batch build script |

## Build
```
vivado -mode batch -source build.tcl
```
The bitstream is written to `build/cam_test_top.bit`. You can also program the prebuilt `bitstream/cam_test_top.bit` directly.

## Module overview
| Module | Role |
|---|---|
| `cam_test_top` | Top level: wiring, switches, HUD, rotated display |
| `ov7670_config`, `ov7670_regs`, `sccb_master` | Camera register setup |
| `ov7670_capture` | Pixel capture (oversampled PCLK) into the frame buffer |
| `frame_buffer` | Dual-clock BRAM frame buffer |
| `color_classify` | Per-pixel target-color test |
| `target_tracker` | Streaming blob tracker: motion acquisition, gated tracking, centroid and box |
| `serial_div` | Serial divider for the centroid |
| `turret_ctrl` | Tilt control, lock detection and fire state machine |
| `pan_ctrl` | Pan control |
| `stepper_pusher` | 28BYJ-48 stepper driver (2-wire, speed ramp) |
| `turret_test` | Manual test patterns for each motor |
| `video_timing`, `clk_gen`, `hex_driver`, `status_display` | Video timing, clocks, displays |
| `debounce` | Push-button debouncing (one press = one action) |

## Wiring
| Part | Board connection |
|---|---|
| Camera D0–D7 | Pmod JA pins 1–4, 7–10 |
| Camera PCLK, HREF, VSYNC, XCLK | Pmod JB pins 1–4 |
| Camera SCL, SDA | Pmod JB pins 7, 8 |
| Camera RESET / PWDN | hard-wired to 3V3 / GND |
| Stepper (ULN2003 board) | JB9 → IN1 (and through a 74HC04 inverter → IN3); JB10 → IN2 (and through an inverter → IN4). Run the 74HC04 at 3.3 V. |
| Tilt servo | SERVO0 |
| Flywheel MOSFET gate | SERVO2 |
| Pan servo | SERVO1 (SERVO3 is not used) |

Run the servos and flywheels from external supplies, and tie all grounds together.
Give the flywheel motors their own thick wires straight to the supply terminals (not through the breadboard ground rail): their start-up current otherwise disturbs the 74HC04 and stepper and the pusher stalls.

## Controls
**Buttons:**
- BTN0: reset.
- BTN1: re-run camera setup (in test mode, one pusher stroke instead).
- BTN2: flip tilt direction.
- BTN3: flip pan direction.

**Normal mode (SW15 down):**
- SW0: arm. Nothing fires unless it is up.
- SW1: tracking on.
- SW2: show the detection mask.
- SW3: loose color threshold.
- SW4: camera test bars.
- SW5: camera diagnostics on the hex displays.
- SW6: mirroring off.
- SW7: flip the image upside down.
- SW9 SW8: target color (00 red, 01 green, 10 blue, 11 dark). These switches also set the pusher stroke, and 00 gives 180°.
- SW10: lock onto any target-colored object, moving or not.
- SW12: target numbers on the hex displays.

**Test mode (SW15 up):**
- SW10: tilt sweep.
- SW11: pan sweep.
- SW12 (needs SW0): fire cycle. The flywheels spin, the stepper pushes once, then the turret reloads.
- SW13 (needs SW0): stepper spins continuously. SW7 reverses it.
- SW14 (needs SW0): flywheels only.
- SW6: stepper runs at a slow diagnostic speed.

**Hex status words:** `SEArCH`, `dEtEct`, `trAcIng`, `LOCKEd`, `FIrE`, `rELOAd`.

## Credits
- The HDMI transmitter (`src/hdmi_tx`) is by RealDigital.org.
- The OV7670 register values are based on the Linux ov7670 driver and the OmniVision OV7670 Implementation Guide.
