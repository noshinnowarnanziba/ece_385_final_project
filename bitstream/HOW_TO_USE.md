# Turret bitstreams: how to use each one

All five files are in this folder. Each one is a complete turret: camera, tracking, aiming and firing all work in every file. They differ only in which extra feature is switched on.

| File | Extra feature |
|---|---|
| `1_all_features.bit` | Everything below, together |
| `2_two_targets.bit` | Sees two red objects and shoots each one once |
| `3_shape_outline.bit` | Traces the target's outline and names its shape |
| `4_hit_miss.bit` | Shows HIT or MISS after each shot |
| `5_search.bit` | Slowly searches when it loses the target |

If anything goes wrong, use `0_fallback_known_good.bit`. That is the version that worked on the board on Dec 11, before any of these features.

---

## Every time: start-up

1. Plug in the FPGA USB and program the bitstream (Vivado, Hardware Manager, Program Device).
2. **Then** switch on the 5 V supply.
3. Put every switch down.
4. Set **SW1 up** (tracking on). The turret now follows red objects.
5. Set **SW10 up** if the target will sit still. With SW10 down, it only picks up a target that moves.
6. **SW0 is the safety.** Down = it never fires. Up = armed, and it fires when it is locked on.

## What's on the screen (all files)

- **Round reticle** (right of centre) = where the dart will go. It is cyan while tracking, green when locked, orange while the flywheels spin up and red when it fires.
- **Dashed line** = the aim height.
- **Bottom text** = what the turret is doing: NO TARGET, TRACKING, LOCKED, FIRE, RELOADING or OUT OF RANGE.
- **Left text** = SAFE (green) or ARMED (red).
- **Fire animation:** a white flash, then an orange ring expanding outwards. After that a bar under the reticle fills during the 3 s reload.
- **Red blinking frame + OUT OF RANGE** = the target is where the turret physically can't turn.

## Aim adjustment (all files)

The barrel is to the right of the camera, so the turret aims a little right of centre.

| SW14 | SW13 | Use when |
|---|---|---|
| down | down | Normal, target about 1–1.5 m away |
| down | up | Target farther away, or darts land left |
| up | down | Target closer, or darts still land right |
| up | up | Correction off |

If the darts go even further right, flip **SW11** up.

## Colour (all files)

| SW9 | SW8 | Hunts for |
|---|---|---|
| down | down | Red |
| down | up | Green |
| up | down | Blue |
| up | up | Dark objects |

The small square in the top-left corner shows the colour it is looking for.

---

## 2_two_targets.bit: two targets, one shot each

1. Put **two red objects** in front of the camera, apart from each other.
2. You'll see a yellow box on the target it picks first and a **light-blue box on the second one**.
3. Set **SW0 up**. It locks on, fires and reloads. Then it **swings to the second object** and fires once.
4. Once both have been shot, the bottom text says **ALL CLEAR** and it stops firing. The object it already shot gets a grey box.
5. **To go again:** flip SW0 down, then up.

With only one object, it fires once and shows ALL CLEAR.

## 3_shape_outline.bit: outline and shape name

1. Show it a **flat cut-out shape** in the target colour (circle, square or triangle), about hand-sized, held flat to the camera.
2. While tracking, a **line traces the shape's edge** instead of a box.
3. The name appears above it: **CIRCLE**, **SQUARE** or **TRIANGLE**.

It is a rough guess from how much of its box the shape fills. A square tilted 45° looks like a triangle to it, so hold squares straight.

## 4_hit_miss.bit: HIT or MISS

1. Use a target that **falls over or gets knocked away** when hit, such as a red cup or a standing card.
2. Arm with SW0 and let it fire.
3. For 2 s after each shot, **HIT** (green) or **MISS** (red) appears above the reticle.

It decides from the camera: if the target disappears or shrinks to under half its size within 3 s, it counts as a HIT. A target that just gets a hole in it will show MISS.

## 5_search.bit: slow search

1. Track a target with SW1 up, then **hide it or take it away**.
2. After about 1 s the bottom text says **SEARCHING**.
3. The turret **sweeps slowly left and right** (about 10 s per side), and tilt drifts gently between three heights.
4. Show the target again and it locks back on.

To stop it searching, set SW1 down. That turns tracking off and the turret holds still.

## 1_all_features.bit: everything together

All of the above at once. The order of events is:

1. **Search:** it finds the targets.
2. **Two targets:** it boxes both.
3. **Outline:** it traces the first one and names its shape.
4. **Fire:** it fires and shows HIT or MISS.
5. **Second target:** it moves on, fires and shows HIT or MISS again.
6. **ALL CLEAR.**

---

## Test mode (SW15 up, all files)

| Switch | What moves |
|---|---|
| SW10 | Tilt sweeps |
| SW11 | Pan sweeps |
| SW13 + SW0 | Stepper spins |
| SW14 + SW0 | Flywheels spin |
| SW12 + SW0 | Full fire cycle on repeat |
| BTN1 + SW0 | One push |

## Buttons

| Button | Does |
|---|---|
| BTN0 | Reset |
| BTN1 | Re-run camera setup (in test mode: one push) |
| BTN2 | Flip tilt direction |
| BTN3 | Flip pan direction |
