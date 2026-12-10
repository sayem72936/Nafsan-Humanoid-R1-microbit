# NAFSAN HUMANOID R1 – micro:bit edition: 3D-printed two-legged walking robot

![NAFSAN HUMANOID R1 micro:bit](Images/humanoid_iso.png)

A small two-legged robot that walks, turns on the spot, moonwalks, waves, dances and avoids obstacles
on its own. It is a small two-legged (biped) walker with arms. This edition runs on a **BBC
micro:bit V2** plugged into a **DFRobot micro:Driver expansion board (DFR0548)** instead of an
Arduino Nano. It moves on **6 SG90 micro servos** (2 hips, 2 ankles, 2 arms) and sees with an
**HC-SR04P** (the eyes in its face). You drive it from a phone over the micro:bit's own
**Bluetooth**, so there is no HC-05 module. The micro:bit's LED display is the robot's **forehead
screen**: it looks out through a window above the eyes.

What changed from the Arduino version:

- The Nano, its expansion board and the HC-05 (with its resistor divider) are replaced by **one
  micro:bit and one micro:Driver**. Every servo plugs straight into the board.
- The buzzer is gone: the micro:bit V2 has a speaker. The battery-voltage divider is gone too.
- The body is 6 mm longer and 12 mm taller, to make room for the micro:Driver and the standing
  micro:bit. The face has a **forehead window** for the display and the A / B buttons. The lid has a
  **slot** for the micro:bit's top edge, so the USB plugs in from above. The Nano USB hole in the side
  wall is gone. Legs, feet, arms and servos are unchanged.
- The program is **MakeCode** (a `.hex` file you drag onto the micro:bit). The phone app is a
  **Web Bluetooth page**, so there is nothing to install.

![The humanoid walking (from the animation)](Images/humanoid_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/humanoid_animation.mp4](Images/humanoid_animation.mp4).

- It shows the parts going together, then the walk, the spin, the moonwalk, the wave, hands up, the dance and auto avoid.
- The joints are driven by a copy of the robot program.
- The body is placed by a simple balance simulation, so it rocks and shuffles the way the real robot does.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 2 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints. |
| `MakeCode/` | **`NafsanHumanoid_microbit.hex`: drag it onto the MICROBIT drive.** `main.ts` + `pxt.json` = the MakeCode project (`robot.ts` = the humanoid part of it). |
| `PhoneApp/` | **`NafsanHumanoid_Controller.html`**: the phone app (Web Bluetooth). `build_app.py` regenerates it. |
| `CAD/` | Parametric source (Python). `humanoid_generator.py` = the parts, `check_fit.py` = fit, collision and balance tests, `bed_layouts.py` = print beds, `mb_hw.py` = the micro:Driver + micro:bit model. `check_fit_report.txt` (in the main folder) = the latest test result. |
| `Images/` | Rendered views, bed previews, the 2D design sheet, the wiring diagram, the step-by-step assembly pictures (`guide/`), the phone app screenshot and the 3D animation. |
| `NAFSAN Humanoid R1 (microbit) - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

Six servos, three on each side:

- **Hip servo** (hangs under the body floor, shaft down): turns the whole leg left or right.
- **Ankle servo** (inside the leg, shaft forward): tilts the foot, so the robot rocks from one foot to the other.
- **Arm servo** (in the side wall, shaft outward): swings the arm forward and up.

It walks the way small two-legged servo robots do:

1. The ankles rock the robot onto one foot.
2. The hips swing the free leg forward.
3. Then it rocks onto the other foot and repeats.

Every move is a set of smooth sine waves, one per joint, a common method for small servo walkers. Both legs
are the same part, both arms are the same part, and the feet come as a left and a right.

| Waving | Walking pose | Inside (lid off) |
|---|---|---|
| ![waving](Images/humanoid_waving.png) | ![walking](Images/humanoid_walking_pose.png) | ![inside](Images/humanoid_inside.png) |

**Main sizes and weight**

- Body: 74.5 × 90 × 90 mm, plus a 3 mm lid. The micro:bit sticks up 6.5 mm through the lid.
- Whole robot: 84 × 129 × 140 mm (length × width with the arms × height).
- Weight: about 340 g with the batteries.
- The centre of mass sits 74 mm above the floor. Standing, it is 16 mm inside the edge of the feet.

### 2D design sheet

All views to scale with the main dimensions, and every part numbered (`Images/humanoid_2D_design_sheet.png`, or the `.svg` to zoom or print sharp):

![2D design sheet](Images/humanoid_2D_design_sheet.png)

## 2. Parts list

| Qty | Part | Notes |
|---|---|---|
| 1 | **BBC micro:bit V2** (V2.0 or V2.2) | V2 is needed for Bluetooth with this program and for the speaker |
| 1 | **DFRobot micro:Driver DFR0548** ("Micro:bit Driver Expansion Board") | 8 servo headers, 4 motor outputs, 3.5–5.5 V input. Same-pinout clones work. |
| 6 | SG90 micro servo (9 g), each with its single-arm horn and screws | MG90S (metal gears) is a drop-in upgrade, good for the 2 hips |
| 1 | **HC-SR04P** ultrasonic sensor (3.3–5 V version, or RCWL-1601) | The eyes. Same size as the HC-SR04. Do not use the 5 V-only HC-SR04: its echo would put 5 V on a micro:bit pin. |
| 1 | 2 × 18650 battery holder (about 77 × 41 × 21 mm) + 2 × 18650 cells | 7.4 V |
| 1 | 5 V buck converter, **3 A or more**: an MP1584EN 3 A mini, a 5 V 3 A RC UBEC, or an XL4015 | Turns 7.4 V into the 5 V the micro:Driver needs. **Never** connect 7.4 V straight to the board. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the lid |
| 1 | 470–1000 µF / 10 V capacitor | Across the buck output, stops resets |
| 4 | Female-female Dupont jumpers | HC-SR04P to the P-headers |
| 4 | M3 × 10 screws | Lid to body (they cut their own thread in the corner posts) |
| 12 + 6 | M2 self-tapping ear screws + horn screws | Included with the servos |
| 1 | Velcro strap, 16 mm wide, about 25 cm | Holds the battery holder |
| — | Double-sided foam tape, thin hook-up wire, a micro-USB data cable | |
| 2 | Optional: rubber strips or silicone pads under the feet | Better grip on smooth floors |

## 3. Printing

Two jobs. Both files are in `STL/`, laid out for a **200 × 200 mm bed** (each layout fits inside 190 × 190 mm), every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_HUMANOID_BED_1_body_lid_tray.stl` | Body (floor down) + lid (top down) + tray | 157 × 163 × 90 mm | none |
| `NAFSAN_HUMANOID_BED_2_legs_feet_arms.stl` | 2 legs + left foot + right foot + 2 arms | 119 × 106 × 28 mm | none |

| Bed 1 | Bed 2 |
|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 25 % infill (use 40 % for the legs, feet and arms if
your slicer allows per-object settings). No supports, no brim needed.

- The horn pockets of the legs face the bed. Turn on elephant-foot compensation (or use a light
  first-layer squish) so the pockets keep their size.
- The NAFSAN / HUMANOID R1 lettering and the micro:bit slot are on the first layer of the lid. Level the bed well.
- The eye holes, the forehead window and the servo windows in the body walls bridge fine without supports.

## 4. Measure first (2 minutes with calipers)

SG90 servos and horns differ slightly between makers. The defaults are typical. If yours differ, change
the number at the top of `CAD/humanoid_generator.py`, then run the scripts again (section 10).

| Parameter | Default | What it is |
|---|---|---|
| `SV_L`, `SV_W` | 22.8, 12.2 | Servo case length and width |
| `FL_Z` | 15.9 | Case bottom to the underside of the mounting ears |
| `FL_HOLE` | 27.8 | Distance between the 2 ear screw holes |
| `HORN_ARM` | 15.0 | Horn centre to the centre of the rounded arm tip |
| `HORN_ROOT_W`, `HORN_TIP_W`, `HORN_T` | 5.8, 4.0, 1.6 | Horn arm width at the hub, at the tip, and thickness |
| `HORN_FIT`, `SV_FIT` | 0.2, 0.3 | Clearances. Raise them if the horn or the servo is too tight. |
| `BATT` | 77, 41, 21 | Battery holder length, width, height |

**Quick test:** print one leg first (6 g). Then check two things:

- A horn presses into the pocket on top.
- A servo slides into the leg from behind.

If both fit, print everything.

## 5. Wiring

![Wiring diagram](Images/humanoid_wiring_diagram.png)

For a sharp version you can zoom or print, open `Images/humanoid_wiring_diagram.svg` (regenerated by
`CAD/humanoid_wiring.py`). Every connection is a plug on the micro:Driver.

**Power**

```
 BATTERY + ──► lid SWITCH ──► BUCK IN+        BUCK OUT+ (5.0 V) ──► micro:Driver power terminal +
 BATTERY – ─────────────────► BUCK IN–        BUCK OUT– ─────────► micro:Driver power terminal –
                                              + 470–1000 µF capacitor across OUT+ / OUT–
```

- **Set the buck to 5.0 V with a multimeter BEFORE you connect it.** The micro:Driver takes 3.5–5.5 V only.
- The power terminal feeds the servo headers (VIN), the motor drivers and the micro:bit.
- Leave the board's own ON / OFF switch on **ON**. The lid switch does the switching. Do not use the DC jack at the same time.

**Signals**

| From | To (micro:Driver header) | Note |
|---|---|---|
| **Left hip** servo | **S1** | Servo plugs: brown = G, red = VIN, orange = S |
| **Right hip** servo | S2 | |
| **Left ankle** servo | S3 | |
| **Right ankle** servo | S4 | |
| **Left arm** servo | S5 | |
| **Right arm** servo | S6 | S7 and S8 stay free |
| HC-SR04P **TRIG** | **P1** (P pin) | |
| HC-SR04P **ECHO** | **P2** (P pin) | |
| HC-SR04P VCC / GND | any **3V3** / **G** pin of the P-header | 3.3 V, never VIN |

**Left and right mean the robot's own left and right.** When it faces you, its left side is on
your right. Label each servo cable (HIP-L, ANK-R …) before you build. It saves a lot of guessing.

## 6. Assembly

**Tools:** small Phillips screwdriver, soldering iron, side cutters, multimeter.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Body (printed, orange) | The main box. Everything else is fitted into it or onto it. | — |
| 2 × SG90 hip servo | In the 2 floor windows from below, shaft down, case towards the front | 2 ear screws each, from below |
| 2 × 18650 holder | Standing on its side against the back wall | Velcro strap through the 2 floor slots |
| Buck converter | On the floor, in the middle | Foam tape |
| 2 × SG90 arm servo | In the side-wall windows from outside, shaft outward | 2 ear screws each, into the wall ribs |
| HC-SR04 | Behind the face, eyes through the 2 holes | Held by the holes and the tray's front edge |
| Tray (printed) | On the 2 ledges inside the side walls | Held down by the lid pins |
| micro:Driver + micro:bit | On the tray, micro:bit socket at the **front**, display facing the face | Foam tape |
| 2 legs (printed) | On the hip servo shafts, pointing forward | The horn screw, from below |
| 2 × SG90 ankle servo | Into the legs from behind, shaft forward and outward | 2 ear screws each, from behind |
| Left foot, right foot (printed) | On the ankle shafts, the wide side outward | The horn screw, from the front |
| 2 arms (printed) | On the arm servo shafts | The horn screw, from outside |
| Lid (printed) + switch | On top, NAFSAN text read from the front, micro:bit through the slot | 4 × M3 × 10 into the corner posts |

![Which part goes where](Images/guide/guide_00_parts_map.png)

### Step 1: Hip servos into the floor

![Step 1: hip servos](Images/guide/guide_01_hip_servos.png)

Turn the body upside down. Push each hip servo case up into its floor window. The shaft points
**down** and sits towards the middle of the robot, and the case points towards the front. The ears
lie flat under the floor. Fix each one with its 2 ear screws from below. Feed the cable up into the
body through the small hole next to it.

### Step 2: Battery and buck converter

![Step 2: battery and buck converter](Images/guide/guide_02_battery_buck.png)

1. Stand the battery holder on its side against the **back** wall. Hold it with the velcro strap
   through the 2 floor slots.
2. **Set the buck converter to 5.0 V before you connect anything to it.** Then stick it with foam
   tape on the floor in the middle.
3. Keep the cables low and tidy: the tray goes on top in step 5.

### Step 3: Arm servos into the side walls

![Step 3: arm servos](Images/guide/guide_03_arm_servos.png)

Push each arm servo into its side window from outside. The shaft points **outward**, at the back end
of the window. The ears lie flat on the outside of the wall. Fix each one with its 2 ear screws into
the ribs inside the wall. The cables stay inside.

### Step 4: HC-SR04 eyes behind the face

![Step 4: HC-SR04](Images/guide/guide_04_sr04.png)

1. Plug a 4-wire cable onto the HC-SR04 pins.
2. Lower it in behind the face, pins **down**.
3. Push it forward until the two eyes stick out through the holes in the face. The tray locks it in
   place in the next step.

### Step 5: Tray, micro:Driver and micro:bit

![Step 5: tray and board](Images/guide/guide_05_tray_board.png)

1. Plug the micro:bit into the micro:Driver socket, **display facing away from the board**.
2. Stick the micro:Driver on the tray with foam tape, with the micro:bit socket at the **front**, so
   the display faces the face of the robot.
3. Screw the buck converter's 5 V wires into the power terminal (+ and –), and lead the other cables
   up through the slots in the tray.
4. Drop the tray onto the 2 ledges. Its front edge stops the HC-SR04P from sliding back, and the
   micro:bit display lines up with the forehead window.

### Step 6: Wire, flash, centre the servos

![Step 6: wiring](Images/guide/guide_06_wiring.png)

1. **Wire everything** as in section 5 and plug in the 6 servos on S1–S6. On each plug, the orange
   signal wire goes on **S** and the brown wire on **G**. The ankle servos are not in the legs yet,
   but plug them in now.
2. **Flash the program** (section 7) and switch on. The robot chirps twice and the display shows a
   sleeping face.
3. Press **A** on the micro:bit (or tap **CALIBRATE** in the app). Every servo goes to 90°.
4. Leave it switched on for steps 7 to 9, so the horns go on at exactly 90°.

### Step 7: Legs and ankle servos

![Step 7: legs and ankle servos](Images/guide/guide_07_legs.png)

1. Press a horn into the pocket on top of each leg.
2. Push the leg onto its hip servo's shaft so that the leg points **straight forward** (front wall at
   the front). Turn the horn one spline tooth at a time until it is as close as possible.
3. Fit the horn screw from below, **before** the ankle servo goes in.
4. Slide the ankle servo into the leg from behind. The case goes through the front window, and the
   shaft points forward, on the **outer** side of the leg.
5. Fix it with its 2 ear screws from behind.

### Step 8: Feet

![Step 8: feet](Images/guide/guide_08_feet.png)

1. Press a horn into the pocket on the back of each foot, with the horn arm pointing **down**.
2. Push the foot onto the ankle shaft so that the sole is flat and the toes point forward.
3. Fix it with the horn screw from the front.

The feet are a left and a right: the wider half of the sole goes on the **outside**.

### Step 9: Arms

![Step 9: arms](Images/guide/guide_09_arms.png)

1. Press a horn into each arm's pocket.
2. Push the arm onto its arm servo's shaft so that it points **straight forward** (that is 90° in
   the calibrate pose).
3. Fix it with the horn screw from outside.

### Step 10: Lid on

![Step 10: lid](Images/guide/guide_10_lid.png)

1. Press the switch into the lid and wire it (section 5).
2. Put the lid on with the NAFSAN text reading from the front. The **micro:bit's top edge slides
   up through the slot**, and the lid's 3 pins press the tray down.
3. Fix it with 4 × M3 × 10 into the corner posts.

The micro:bit's USB socket now faces up above the lid, so you can flash it without opening the robot.

![Finished robot](Images/guide/guide_11_finished.png)

**Finally, trim the servos** (section 8) so it stands straight.

## 7. The micro:bit program (MakeCode)

**Flash the ready-made file (easiest):**

1. Plug the micro:bit into the computer with a micro-USB **data** cable. A drive called **MICROBIT** appears.
2. Drag **`MakeCode/NafsanHumanoid_microbit.hex`** onto it. The yellow LED flashes, and the program starts when it stops.

**Open it in the editor to change it:**

1. Go to **https://makecode.microbit.org**.
2. Choose **Import → Import File**, then pick the `.hex` file (or start a new project and paste
   `MakeCode/main.ts` into the JavaScript view).
3. The Bluetooth extension is included. Edit, then **Download** and drag the new `.hex` onto MICROBIT.

The project is set to **"No pairing required"**: any phone can connect without a PIN.

**Behaviour**

- **Manual:** hold a direction in the app. The robot walks while you hold and stops when you let go.
- **Auto avoid:** it walks forward. If something is closer than 20 cm, it beeps, walks back for 3
  steps, turns a random way for 4 steps and carries on.
- **Failsafe:** the app repeats the held button every 200 ms. If the phone disconnects, the robot stops within 0.7 s.
- **Telemetry:** the app shows the distance the eyes see.
- **Forehead screen:** a sleeping face = waiting, a tick = connected, a duck = walking, a happy face =
  an action, a target = calibrate, a surprised face = auto avoid.
- **micro:bit buttons:** **A** = calibrate pose, **B** = wave, **A+B** = auto avoid on / off. These work without a phone.
- **Joint limits:** hips and ankles ±30°, arms 5° … 175°. `check_fit.py` tests this whole range for collisions.
- **Smooth moves:** every move fades in from the pose the robot is in, so switching moves never makes it jump.

**Commands** (text over the Bluetooth UART, each followed by a newline). Any "Bluetooth UART" app can send them.

| Key | Action | Key | Action |
|---|---|---|---|
| F B L R S | forward, back, turn left, turn right, stop | Y T | moonwalk left / right |
| 0–9, q | speed slow … fast | P | home pose (stop everything) |
| W U | wave / hands up | E Z J | dance / swing / bounce |
| A M | auto-avoid / manual | V v | horn on / off |
| C | calibrate: every servo to 90° | X | servo test: each joint moves in turn |
| D | stop everything, horn off | # | sent by the app: failsafe + telemetry on |

## 8. Trimming (after assembly)

Press **A** on the micro:bit (or tap **CALIBRATE**). Every servo goes to 90°. Look at the robot:

- Both legs point straight forward.
- Both soles are flat on the floor.
- Both arms point straight forward.

A spline tooth is about 17°, so some joints will be a few degrees off. Correct them in `TRIM` at the
top of `robot.ts` (degrees, in the order hip L, hip R, ankle L, ankle R, arm L, arm R). Download the
new `.hex` and flash it.

**Direction test:** send `X` (or tap **SERVO TEST**). The robot moves one joint at a time:

1. the left hip, then the right hip: the toes should turn to the robot's **left**;
2. the left ankle, then the right ankle: the **left edge** of the foot should go up;
3. the left arm, then the right arm: the arm should come **up in front**.

If a joint moves the other way, flip its sign in `DIR` and flash again. With SG90s mounted as
described the defaults are right.

## 9. Phone app

![Phone app](Images/phone_app.png)

The app is one web page, `PhoneApp/NafsanHumanoid_Controller.html`. It uses Web Bluetooth to talk
to the micro:bit directly.

1. **Put it on the phone.** Copy the file to the phone and open it in **Chrome** (Android), or host
   the `PhoneApp` folder on any https site, for example GitHub Pages. On an iPhone or iPad, open it
   in the free **Bluefy** browser, because Safari has no Web Bluetooth. Chrome or Edge on a laptop
   also work.
2. Switch the robot on. Tap **CONNECT** and pick **"BBC micro:bit [xxxxx]"**. On Android, allow
   Bluetooth / "Nearby devices" when asked.
3. Chrome menu → **Add to Home screen** makes it open like an app.

The screen has:

- **D-pad:** forward, back, turn left/right, stop. Hold to walk.
- **Moonwalk buttons:** slide sideways to the left or right while you hold.
- **Speed slider** (1–10).
- **Action buttons:** WAVE, HANDS UP, DANCE, SWING, BOUNCE, HORN (hold).
- **Mode buttons:** MANUAL, AUTO AVOID, HOME, CALIBRATE and SERVO TEST (section 8).
- **Live readout** of the distance the eyes see.

## 10. Changing the design

```
cd CAD
pip install manifold3d numpy pillow
python humanoid_generator.py   # parts + pictures (CAD/build, Images)
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python design_sheet.py         # 2D design sheet -> Images/
python humanoid_wiring.py      # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/ (a few minutes)
python animate.py              # 3D animation -> Images/humanoid_animation.mp4 (about 15 minutes, needs ffmpeg)
python build_guide_pdf.py      # this README -> the Build Guide PDF (needs Chrome or Edge)
python ../PhoneApp/build_app.py               # phone app
python ../../Common/build_firmware.py "Nafsan Humanoid R1 (microbit)"   # .hex (needs Node.js + pxt-microbit)
```

The motion code lives twice: in `MakeCode/robot.ts` and in `CAD/firmware_sim.py`, a line-by-line
Python copy. The tests and the animation use the Python copy. `check_fit.py` checks that both have
the same tables, so change both together.

**What `check_fit.py` tests (109 checks, all passing, see `check_fit_report.txt`):**

- **Parts:** every printed part is one solid piece, and the right foot is the mirror of the left.
- **Servos:** each of the 6 servos fits its window, can actually be put in (the way the guide says),
  and its ear screws hit pilot holes in solid plastic.
- **Horns:** each horn fits its pocket and is locked against turning.
- **Screwdriver access:** every horn screw and every ear screw can be reached with a screwdriver, in
  the order of the guide.
- **Body:** the lid screws line up with the posts. The tray rests on the ledges and goes in from the
  top, and the lid pins hold it down. The HC-SR04 goes in and is held there.
- **Assembly:** nothing clashes in the assembled robot (servos, battery, buck, micro:Driver with its
  plugs, micro:bit with its buttons and USB socket, switch, screws). The micro:bit pokes up through
  the lid slot and its display faces the forehead window.
- **Motion:** each leg and arm moves through its whole firmware range without hitting the body.
  The two legs and feet never touch each other in any pose the firmware makes: all moves, all actions,
  all speeds, and switching between moves.
- **Standing and walking:** both soles are flat on the floor and nothing else touches it.
  The robot stands stable. Every move is run through the balance simulation for 6–14 s: it must go
  the right way and never fall over.

The balance simulation (`biped_sim.py`) is quasi-static: it is good for slow, shuffling biped walking, but
it ignores momentum and slipping. On a real floor the speed and turning rate will differ a little
from the simulation.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| MICROBIT drive does not appear | Use a USB **data** cable, not a charge-only one. |
| micro:bit resets when it moves, servos twitch | The servos need the buck's 5 V (3 A+) and the capacitor. Charge the cells. Check the power terminal screws are tight. |
| Phone cannot find the robot | Use Chrome (Android) or Bluefy (iPhone). The micro:bit must be running this program: the display shows a sleeping face before you connect. Switch Bluetooth and Location on (older Android). |
| Nothing moves, display is on | Check the board's own ON / OFF switch, and that the 5 V reaches the power terminal. |
| Eyes always read "--" | HC-SR04P TRIG on P1, ECHO on P2, VCC on 3V3. A 5 V-only HC-SR04 does not work at 3.3 V. |
| A joint moves the wrong way | Run the servo test (`X`, section 8) and flip that joint's `DIR`. |
| Walks in a curve | Trim the hips (section 8) so both legs point straight forward in calibrate pose. |
| Falls over sideways, or the feet drag | Trim the ankles so both soles are flat. Use a lower speed. Add rubber strips to the soles. |
| Hardly moves on carpet | Small biped robots shuffle. Walk them on a hard, smooth floor. |

## Licence

© 2026 NAFSAN ROBOTICS. Everything here (3D designs, pictures, video, this guide and all the code) is
licensed **CC BY-NC-SA 4.0: non-commercial use only**. You may build, change and share it for personal,
school and club use if you credit NAFSAN ROBOTICS and share your changes the same way. Selling parts, kits,
robots or files, or using the code or designs commercially, needs written permission. See [LICENSE](LICENSE).

BBC micro:bit is a trademark of the Micro:bit Educational Foundation. NAFSAN ROBOTICS is not connected with or endorsed by the Foundation.
