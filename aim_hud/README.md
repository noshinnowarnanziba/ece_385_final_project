# aim_hud version

This folder holds the complete source of the `cam_test_top_aim_hud.bit` build: the last bitstream we programmed on the board on Dec 11.

Compared with the board-tested fallback (`../bitstream/0_fallback_known_good.bit`), it adds:
- **HUD:** aim reticle, status text (NO TARGET, TRACKING, LOCKED, FIRE, RELOADING, OUT OF RANGE, SAFE/ARMED), fire flash and ring, reload bar, blinking out-of-range frame.
- **Aim offset:** the barrel sits beside the camera, so pan steers the target to a row offset from centre. SW14 SW13 pick the offset (00 = 24 px, 01 = 12 px, 10 = 40 px, 11 = none); SW11 puts it on the other side.

It does not have the two-target, shape, HIT/MISS or search features in `../src`. Its tracker is the earlier single-target one.

## Contents
| Path | Contents |
|---|---|
| `bitstream/cam_test_top_aim_hud.bit` | Prebuilt bitstream (timing met, WNS +0.654 ns) |
| `src/` | All design sources; the top module is `cam_test_top` |
| `constraints/` | Pin and clock constraints (same as the main project) |
| `build.tcl` | Batch build script |

## Build
```
vivado -mode batch -source build.tcl
```
The bitstream is written to `build/cam_test_top.bit`.

Switches, buttons and wiring are the same as in the main README.
