# Torque, grip force and strength

These are design estimates for both arms. The web page shows the torque live for the pose and load on screen. Nothing here was measured on a real arm.

## How it is worked out

**1. Weigh the parts.** Mass = volume from the Blender model x density. Main metal parts are taken as aluminium (2.70 g/cm³), shafts and screws as steel (7.85), covers as plastic (1.05). Motors use 4.5 g/cm³, which gives about 0.70 kg for the NEMA 23. The moving parts weigh 7.6 kg on the SCARA and 11.6 kg on the robot arm.

**2. Torque to hold still.** T = m x g x d, added up for every part past the joint, where d is the horizontal distance from the joint. On the SCARA, the shoulder and elbow need no torque to hold still: their axes are vertical, so the bearings carry the weight.

**3. Torque to speed up.** T = I x α. I is the moment of inertia of everything past the joint and α is the angular acceleration, 3 rad/s² unless the **How quickly it speeds up** slider is moved. All joints are assumed to start together in the worst direction.

**4. Torque at full speed.** A turning shoulder also pulls on the elbow. This is checked at 3 rad/s per joint on the SCARA, the limit in `config.py`, and at 1 rad/s on the robot arm.

**5. Lift screw.** T = F x lead / (2π x efficiency), with an 8 mm lead and 50% efficiency.

**6. Grip.** Each side must press with F = m x a / (2µ). Friction µ is taken as 0.5, and a is gravity plus the speeding up. The factor 2 is there because two sides hold the load.

**7. Margin.** Margin = torque the motor can give / worst-case torque. This project asks for 1.5 or more.

### Worked example: SCARA shoulder, steel cylinder

*Speeding up.* Stretched straight, I about the shoulder is 0.817 kg·m² for the arm plus 0.388 x 0.5² = 0.097 for the load, so 0.914 kg·m². At 3 rad/s² that needs 0.914 x 3 = 2.74 N·m. Starting the elbow at the same time adds 0.73, which gives 3.48 N·m.

*Full speed.* With the elbow at 90° and both joints turning the same way at 3 rad/s, the swinging outer link pulls on the shoulder with 4.11 N·m. This is larger, so it is the worst case.

The motor gives 1.3 N·m holding torque x 0.5 (usable while turning) x 10 (gearbox) x 0.9 (efficiency) = 5.85 N·m. The margin is 5.85 / 4.11 = 1.4. Because full speed decides it, that slider changes this result only above about 3.5 rad/s².

## SCARA results

At 3 rad/s², torque in N·m:

| Motor | Can give | Worst, no load | Worst, 388 g steel | Margin with steel |
|---|---|---|---|---|
| Shoulder, NEMA 23 x 56, 10:1 | 5.85 | 3.48 | 4.11 | 1.4, low |
| Elbow, NEMA 17 x 40, 20:1 | 3.12 | 1.16 | 1.37 | 2.3 |
| Lift, NEMA 17 x 34, 8 mm lead | 0.128 | 0.025 | 0.035 | 3.6 |

| Load | Gripper servo needs | Margin (servo gives 0.089) |
|---|---|---|
| Test tube, 20 g | 0.018 | 4.8 |
| Cardboard box, 50 g | 0.042 | 2.1 |
| Medicine bottle, 120 g | 0.098 | 0.9, too weak |
| D battery, 140 g | 0.121 | 0.7, too weak |
| Steel cylinder, 388 g | 0.343 | 0.3, too weak |

**What this design needs**
- A stronger gripper servo: at least 0.51 N·m usable, about 1 N·m at stall, to hold every example load. That is a standard-size servo, which does not fit the present 23 x 12 mm slot.
- A slightly lower top speed with the steel cylinder: at 2.9 rad/s instead of 3, the shoulder margin reaches 1.5. Gentler starts alone do not help.
- A brake or a powered motor on the lift, because an 8 mm lead screw can slide down when the power is off.

## Robot arm results

At 3 rad/s² with the 45 g bottle, torque in N·m:

| Motor | Can give | Worst case | Margin |
|---|---|---|---|
| Base | 36 (assumed) | 5.1 | 7.0 |
| Shoulder | 36 peak | 37.3 | 0.96, too weak |
| Elbow | 36 peak | 14.7 | 2.4 |
| Forearm roll | 4 (assumed) | 1.9 | 2.1 |
| Wrist | 4 (assumed) | 2.0 | 2.0 |
| Finger motor, N20 | 0.098 | 0.055 | 1.8 |

The load hardly matters here. About 30 of the 37 N·m is the arm's own weight at full stretch. In the Pick and drop movement the shoulder needs about 14.4 N·m, a margin of 2.5.

**What this design needs**
- A shoulder motor that gives about 56 N·m, or a lighter arm, or a spring that carries part of the weight. The upper arm is modelled as solid metal and weighs 2.6 kg, so hollowing it out helps, but not enough alone.
- Motors that can supply this torque for as long as the arm holds still. 36 N·m is a repeated peak rating; continuous ratings are lower.
- Brakes on the shoulder and elbow, because the arm falls when the power is off.

## What the simulation does with a weak grip

The page compares the force the gripper can keep up with the force the load needs.

- **Margin 1 or more:** the load is held.
- **Below 1:** the motor can push harder for a moment, at its stall torque. The page allows 0.7 s, then the load slides out and drops.
- **Too weak even at stall:** the load is never lifted.

With the motors above, the limit is about 100 g for the SCARA gripper and 80 g for the thumb and index finger. The **Motor torque** slider makes every motor weaker or stronger, from 0.1 to 8 times the design. Lower it until the grip cannot hold a load and the load drops. The steel cylinder is held from about 3.9 on the SCARA and 4.9 on the robot arm. Stronger motors would be bigger and heavier; that weight is not counted, and shafts, cords and gears were not checked for the extra torque.

Lowest **Motor torque** setting with which each load can be picked up and carried (1 is the design). Below it, the grip fails and the load drops, or the arm cannot lift itself (see *Weak motors* below):

| SCARA | Setting | Robot arm | Setting |
|---|---|---|---|
| Test tube, 20 g | 0.3 | Table tennis ball, 2.7 g | 0.4, for the arm itself |
| Glue stick, 40 g | 0.5 | Marker pen, 15 g | 0.4, for the arm itself |
| Cardboard box, 50 g | 0.5 | AA battery, 23 g | 0.4, for the arm itself |
| Wooden block, 73 g | 0.7 | Glue stick, 30 g | 0.4 |
| Candle, 80 g | 0.8 | Cardboard box, 30 g | 0.4 |
| Medicine bottle, 120 g | 1.2 | Wooden block, 35 g | 0.5 |
| D battery, 140 g | 1.4 | Medicine bottle, 45 g | 0.6 |
| Tin of paint, 200 g | 1.8 | Golf ball, 46 g | 0.6 |
| Steel cylinder, 388 g | 3.9 | Juice bottle, 70 g | 0.9 |
| | | Aluminium cylinder, 134 g | 1.7 |
| | | Steel cylinder, 388 g | 4.9 |
| | | Bucket of water, 400 g | 0.6 |
| | | Bucket of sand, 600 g | 0.9 |
| | | Bucket of steel nuts, 1000 g | 1.5 |

Loads lying down:

| SCARA | Setting | Robot arm | Setting |
|---|---|---|---|
| Plastic pipe, 45 g | 0.5 | Marker pen, 15 g | 0.4, for the arm itself |
| Juice bottle, 90 g | 0.9 | AA battery, 23 g | 0.4, for the arm itself |
| D battery, 140 g | 1.4 | Wooden block, 34 g | 0.5 |
| Wooden block, 156 g | 1.5 | Medicine bottle, 45 g | 0.6 |
| | | Aluminium cylinder, 134 g | 1.7 |

Turning a load on its side does not change its weight or the friction, so it needs the same grip. Most of these loads lie on a low stand, because the grippers cannot reach low enough to take a thin load from the floor. If one falls beside its stand, the simulation puts it back after 1.5 seconds.

The weights are typical values, not measurements. All loads use the same friction of 0.5.

### The load that needs all five fingers

The robot arm's bucket of sand weighs 600 g. Four fingers hook under its handle and carry the weight, and the thumb closes the front so the handle can't roll out. No friction is needed.

- The finger motor gives 0.098 N·m on a 6.4 mm spool, and 30% is lost: cord pull = 0.098 / 0.0064 x 0.7 = 10.7 N.
- The cord runs 5.3 mm from the knuckle and the handle rests about 31 mm from it: each finger lifts 10.7 x 5.3 / 31 = 1.8 N.
- The bucket needs 0.6 x 10.5 = 6.3 N while it moves. Four fingers give 7.3 N, a margin of 1.17. Three give 5.5 N, a margin of 0.87, so it falls.

With **Motor torque** at 1.2 or more, three fingers are enough. The four fingers are assumed to share the weight equally, and only the first knuckle is counted. Torque for the bucket is worked out with the hand hanging down.

This is a simple model: friction is 0.5 for every load, the 0.7 s is chosen, and loads never tip over: they land the way they were held.

## Weak motors: slowing down and sinking

A weak grip is not the only thing that changes the movement. For every joint, the page works out the torque needed to hold still and the torque needed to move normally.

- **Enough torque:** the joint moves at normal speed. This is the case nearly everywhere at the design torque.
- **Enough to hold, not enough to move normally:** the joint moves slower against its load. Share of normal speed = torque left after holding / extra torque needed to move.
- **Not enough to hold:** the joint sinks. Speed = missing torque / inertia x 0.25 s, at most 1.2 rad/s. The 0.25 s stands for friction in the gearbox and is chosen, not measured. The arm still stops before it touches the floor.

Example: with the arm stretched out so that the shoulder needs 22.5 N·m, a **Motor torque** of 0.4 gives 0.4 x 36 = 14.4 N·m, so the shoulder sinks.

The SCARA's shoulder and elbow turn flat and hold no weight, so weak motors make them slower but they never sink. Only its lift can: the shaft and gripper need 0.024 N·m on the screw, and at 0.1 the motor gives 0.013. The team's `sim.py` still works out the angles; the 3D page follows them more slowly.

## Live graphs

The left graph shows the joint angles. The right one shows the torque each motor uses, as a percentage of what it can give, over the last 20 seconds. It includes holding, moving and speeding up. Speed and acceleration are taken from the movement on screen, smoothed, and kept within the values used in the table. Above 100%, the motor is too weak. The graph is cut off at 150%, but the numbers below it are not.

## Strength

Worst-case torque, with a yield strength of 276 MPa for 6061-T6 aluminium and 350 MPa for medium-carbon steel. The limit used here is a margin of 2. Run `python cad/strength_checks.py` to repeat it.

| Part | Stress (MPa) | Margin | Result |
|---|---|---|---|
| SCARA link 1 at the shoulder | 2 | 126 | OK |
| SCARA link 2 at the elbow | 1 | 320 | OK |
| SCARA shoulder shaft, 15 mm | 140 | 2.5 | OK |
| SCARA elbow shaft, 15 mm | 31 | 11 | OK |
| Robot arm shoulder yoke plates | 6 | 46 | OK |
| Robot arm shoulder shaft end, 10 mm | 329 | 1.1 | Low |
| Robot arm shoulder motor shaft, 8 mm | 643 | 0.5 | Too weak |
| Robot arm elbow shaft end, 10 mm | 130 | 2.7 | OK |
| Robot arm elbow motor shaft, 8 mm | 253 | 1.4 | Low |
| Robot arm wrist motor shaft, 6 mm | 84 | 4.2 | OK |

The robot arm's shoulder shafts should be at least 13 mm thick, and the elbow motor shaft at least 9 mm. The SCARA's links bend about 0.15 mm at the tool under their own weight and the steel cylinder.

## Motor ratings used

| Motor | Rating | Source |
|---|---|---|
| NEMA 23 x 56 | 1.3 N·m holding | [Joy-it NEMA23-05](https://joy-it.net/files/files/Produkte/NEMA23-05/NEMA23-05_Datasheet_2025-09-24.pdf) |
| NEMA 17 x 40 | 4.0 kg·cm (0.39 N·m) holding | [The Pi Hut](https://thepihut.com/collections/adafruit-robotics-cnc/products/nema-17-stepper-motor-42mm-x-40mm) |
| NEMA 17 x 34 | 0.255 N·m holding | [Neoton 42BHM34](https://pdf.directindustry.com/pdf/neoton-motor/42bhm34-060-15-datasheetpdf/4621460-1151558.html) |
| 10:1 gearbox | 90% efficiency, 15 N·m limit | [StepperOnline MG10](https://www.omc-stepperonline.com/nema-23-stepper-motor-l-76mm-gear-ratio-10-1-mg-series-planetary-gearbox-23hs30-2904s-mg10) |
| Micro servo | 1.8 kg·cm (0.18 N·m) stall at 4.8 V | [MG90S](https://cdn.shopify.com/s/files/1/1509/1638/files/MG90S_Micro_Servo_Datenblatt_AZ-Delivery_Vertriebs_GmbH.pdf) |
| N20, 298:1 | 4.0 kg·cm (0.39 N·m) stall, about 25% usable | [Pololu 994](https://pololu.com/product/994/specs) |
| 70 mm joint gear | 23 to 36 N·m repeated peak | [Harmonic Drive catalogue](https://harmonicdrive.de/fileadmin/user_upload/Robotik_EN_2022_final.pdf) |

**Assumed, not looked up:** half of holding or stall torque is usable while moving, the 20:1 elbow gearbox is 80% efficient, the base motor gives 36 N·m, and the roll and wrist motors give 4 N·m. The model does not state gear ratios, so 10:1 and 20:1 were chosen here. The robot arm's shoulder and elbow motors are 66 mm wide, slightly smaller than the 70 mm gear in the source.

## Not covered

Bearing life, screw and key strength, gear teeth, vibration, heat in the motors, fatigue, wire weight and what happens in a crash. Check the data sheet of the exact motor before buying anything.
