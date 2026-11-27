# Gurdy 4.0 — S1 parts pick (2026-11-27)

The masses and data go into `ros2_ws/src/gurdy4_description/config/robot.yaml` (each item carries `src:`). The
budget and checks come from `scripts/check_description.py` (28/28 pass). **Nothing has been bought, weighed or
measured by us.**

* **datasheet:** the maker's or a retailer's spec sheet. Where listings disagree, the most common figure is used and
  the disagreement is noted.
* **testbench:** an independent thrust-stand page.
* **estimate:** no source found; to be weighed.

## Parts

| item | part | key numbers | mass used | src |
|---|---|---|---|---|
| motors (4) | **T-Motor F90 2806.5 1300KV** (adopted in the efficiency pass, below) | 6S, GF 7042: **2117 g max** @ 971 W; 434 g @ 63.5 W (35 %, 6.8 g/W) | 46.6 g each incl. cable | datasheet (T-Hobby / LIGPOWER test table) |
| props (4) | **Gemfan 7042** (7 inch, 2-blade) | the prop of the thrust rows above | 7 g each | estimate |
| motor bell (rotating part) | (part of the motor) | for the URDF rotor link | 14 g | estimate |
| prop guards (4) | printed rings, r = 96 mm | about 10 % thrust loss assumed | 18 g each | estimate |
| *(replaced)* | Emax RSII 2306 1750KV + Gemfan 5149 | 6S: 1704 g max @ 809 W; 594 g @ 192 W | 27.4 g | testbench (miniquadtestbench uid=240) |
| ESC | **SpeedyBee BLS 50A 4-in-1**, 3-6S | 50 A per motor, more than the 34 A measured at full throttle | 8 g (about 4 g inferred + wires) | estimate (from a stack weight) |
| flight controller | **Matek H743-SLIM** (IMU, baro), 2-8S | runs PX4 / ArduPilot (PX4 SITL path) | 7 g | datasheet |
| battery | **CNHL Black Series V2.0 6S 1500 mAh 130C XT60** | 22.2 V, 33.3 Wh | 232 g (listings: 230-251 g) | datasheet |
| companion computer | **Raspberry Pi Zero 2 W** + heatsink | ROS 2 bridge for LiDAR / flow / camera; the LLM, VLN and agent stay off-board (Gurdy 3.0 host) | 16 g | estimate (no weight found) |
| frame | custom carbon plates, 300 mm wheelbase, 4 arms | | 100 g + 4 x 16 g | estimate |
| wiring + BECs | 5 V BEC, **8.4 V >= 10 A servo BEC** | | 45 g | estimate |
| hip yaw servos (4) | **KST X12-508** | 6.2 kg.cm @ 8.4 V, 0.07 s/60 | 20 g | datasheet |
| hip pitch servos (4) | **KST X15-1809** (brushless) | 18 / 22 / 24 kg.cm @ 6.0 / 7.4 / 8.4 V | 45 g | datasheet (retailer listings) |
| knee servos (4) | **KST X15-1809** (was X12-508: at its 0.61 N.m cap standing in Gazebo) | 22 / 24 kg.cm @ 7.4 / 8.4 V | 45 g | datasheet; choice: `docs/knee_trade_study.md` |
| claw servo | **KST X12-508** + rack-and-pinion housing | about 5 N grip (estimate) | 20 g + 10 g | datasheet + estimate |
| leg links, brackets, feet, fingers | printed / carbon tube | | 8 + 10 + 12 g per leg; 2 x 8 g | estimate |
| 2D LiDAR | **LDROBOT LD06** | 360 deg, 12 m | 42 g (without cable) | datasheet |
| front RGB-D | **Luxonis OAK-D Lite** | stereo depth + on-camera NN: YOLO can run on the camera | 61 g | datasheet |
| down camera | Raspberry Pi Camera Module 3 class | | 4 g | estimate (no weight found) |
| flow + range | **MicoAir MTF-01** | optical flow + 8 m ToF | 4.5 g | datasheet |
| IMU | in the Matek H743-SLIM | | (in the FC) | datasheet |

## What changed from the S0 estimate, and why

1. **The leg servos.** S0 assumed 25 g servos with >= 10 kg.cm. The search found **no 25 g servo with 10 kg.cm**.
   Standard-size 10 kg.cm servos weigh about 57 g (e.g. Multiplex D625MW). The pick is a mixed set:
   * hip pitch: KST X15-1809 (45 g, 22 kg.cm), which does the real work;
   * hip yaw and knee: KST X12-508 (20 g, 6.2 kg.cm), because the tibia is near vertical and the knee torque is
     small. A new check covers it: knee torque with the tibia 20 deg off vertical = 45 % of 6.2 kg.cm.
   * **Revised 2026-11-27 (Gazebo):** that check missed the friction-locked feet. The knee sat at its cap standing.
     Knees are now KST X15-1809. Hip yaw stays X12-508, because the body-shift leg sequence keeps loaded feet from
     sliding (`docs/knee_trade_study.md`).

   Legs: 372 -> 460 g. The hip pitch margin is now large: crawl stance at 25 % (was 56 %), and a motor cut at 0.15 m
   at 48 % (was 111 %).
2. **6S and 5.1-inch props instead of 4S and 6-inch.** The only full thrust table found for a 2306 motor is the
   testbench run at about 24 V with 5-5.1-inch props. No 4S or 6-inch table was found (T-Motor's page did not load).
   The frame shrinks to a 250 mm wheelbase and the footprint to 0.40 m.
3. **Hover power is now interpolated in the measured thrust/power table** (`rotors.thrust_table`). It no longer uses
   momentum theory with an assumed figure of merit. The measured data show that S0's model was **too optimistic**: at
   about 340 g per motor the measured efficiency is about 3 g/W.

## Budget with these parts (S1, before the efficiency pass; current numbers: "Propulsion options" below)

| quantity | S0 estimate | **S1 parts** |
|---|---|---|
| mass without payload | 1301 g | **1249 g** |
| T/W empty / with 100 g | 2.77 / 2.57 | **4.91 / 4.55** |
| hover throttle (thrust fraction) | 0.39 | 0.22 |
| hover power with payload | 304 W | **505 W** |
| flight time empty / with payload | 5.7 / 5.1 min | **3.4 / 3.2 min** |
| walking time | 60 min | 59 min |
| energy per metre, fly / walk | 380 / 260 J/m | 631 / 270 J/m |
| one takeoff + landing | 3.8 kJ = 15 m of walking | 6.4 kJ = 24 m of walking |

**Reading.** Thrust-to-weight is far above the >= 2.0 target. These motors are built for racing, so the robot
hovers at only 22 % throttle, where efficiency is poor, and flight time is short. **Flying is for short hops.**
A 6 m hop with takeoff and landing takes about 20 s and uses about 8 % of the battery. The walk / fly rules
(40 % to take off, a 30 % reserve) still hold.

**Options (not adopted: no sourced numbers yet):**

| battery | mass | T/W with payload | flight empty / payload | walking |
|---|---|---|---|---|
| 6S 1500 mAh (baseline, datasheet) | 1249 g | 4.55 | 3.4 / 3.2 min | 59 min |
| 6S 2200 mAh (about 340 g, estimate) | 1357 g | 4.21 | 4.6 / 4.3 min | 87 min |
| 6S 3000 mAh (about 460 g, estimate) | 1477 g | 3.89 | 5.8 / 5.5 min | 118 min |

* A bigger battery is the cheapest gain, and the mass target allows up to about 3000 mAh.
* Lower-KV motors with 6-7-inch props would hover more efficiently but need a sourced thrust table first.
* The bigger lever, an efficient-hover motor and prop, is an S1b task for when real parts are bought: a
  thrust-stand measurement.

**Gazebo model.** max thrust 15.04 N per motor (1704 gf x 0.9), k_f = 1.504e-5 at w_max = 1000 rad/s (sim value).
The velocity controller's gains will need retuning for T/W 4.5 (S3).

## Sources

* Motor + prop thrust: [miniquadtestbench Emax RSII 2306 1700kv data](https://miniquadtestbench.com/assets/components/motordata/motorinfo.php?uid=240), [summary](https://miniquadtestbench.com/emax-rsii-2206-and-2306-1700kv.html)
* KST X12-508: [KST datasheet](https://cdn.shopify.com/s/files/1/0309/5248/9004/files/KST_0203_X12_508_V8Datenblatt_02_2021_de.pdf), [Rotorama](https://www.rotorama.com/product/kst-x12-508-20g-0-07s-6-2kg)
* KST X15-1809: [technical spec](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X15-1809_Technical_Specifcation..pdf), [openelab](https://openelab.com/products/kst-x15-1809-v8-0)
* Heavier 10 kg.cm reference: [Multiplex D625MW](https://shop.multiplex-rc.de/en/servo-d-625-mw-p4453/); 15 mm alternative [KST X15-908](https://openelab.com/products/kst-x15-908-v8-0) (40 g, 9.2 kg.cm @ 8.4 V)
* LD06: [datasheet](https://www.debix.io/Uploads/Temp/file/20220921/LDrobot_LD06_Datasheet.pdf), [ArduPilot](https://ardupilot.org/copter/docs/common-ld06.html)
* OAK-D Lite: [Core Electronics](https://core-electronics.com.au/luxonis-oak-d-lite.html), [SparkFun](https://www.sparkfun.com/luxonis-oak-d-lite.html)
* MTF-01: [ArduPilot](https://ardupilot.org/copter/docs/common-mtf-01.html), [Rotorama](https://rotorama.com/product/micoair-mtf-01-optical-flow-a-range-sensor)
* Battery: [CNHL Black Series V2.0 6S 1500](https://chinahobbyline.com/id/products/4-packs-cnhl-black-series-v2-0-1500mah-22-2v-6s-lipo-battery-130c-with-xt60-plug), [GetFPV](https://www.getfpv.com/cnhl-black-series-v2-0-1500mah-22-2v-6s-130c-lipo-battery-xt60.html)
* Matek H743-SLIM: [GetFPV](https://www.getfpv.com/matek-h743-slim-flight-controller.html); SpeedyBee BLS 50A: [FPVFaster](https://www.fpvfaster.com.au/collections/esc/products/speedybee-bls-50a-4in1-esc-30-5x30-5mm), [Oscar Liang review](https://oscarliang.com/speedybee-f405-v3/)


## Propulsion options (efficiency pass, 2026-11-27 afternoon)

**Problem.** The Emax 2306 + 5.1-inch racing setup hovered at 22 % of its thrust and gave about 3.2 min of flight.
**Goal:** >= 5 min with T/W >= 2.0 at the 100 g payload, props clear of the legs, mass <= 1.5 kg.

**Method.** Same budget code (`gurdy4_core.robot.budget`) with each option's part masses and the measured thrust/power
table. The motor masses are datasheet values; the 7-inch prop, guard, arm and bell masses are estimates. For Li-ion,
T/W is limited by the cell's 45 A continuous rating: 45 A x ~21 V under load (estimate) shared by 4 motors.

| option | mass | T/W with 100 g | hover W (payload) | flight empty / payload | footprint | verdict |
|---|---|---|---|---|---|---|
| A: Emax RSII 2306 + Gemfan 5149, 6S 1500 LiPo (S1) | 1249 g | 4.55 | 505 | 3.4 / 3.2 min | 0.40 m | too short |
| B: **T-Motor F90 1300KV + HQ 7040** (3-blade), 6S 1500 LiPo | 1382 g | 5.73 | 269 | 6.5 / 5.9 min | 0.49 m | OK |
| **C: T-Motor F90 1300KV + Gemfan 7042** (2-blade), 6S 1500 LiPo | **1376 g** | **5.16** | **246** | **7.1 / 6.5 min** | 0.49 m | **adopted** |
| D: F90 + GF 7042, 6S1P Molicel P42A Li-ion (90.7 Wh, ~433 g est.) | 1577 g | 2.20 (45 A limit) | 295 | 16.3 / 14.7 min | 0.49 m | over 1.5 kg; T/W margin thin |
| E: Emax 2306 + 5149, 6S1P P42A Li-ion | 1450 g | 1.59 (45 A limit) | 574 | 8.1 / 7.6 min | 0.40 m | fails T/W |

**Why C.** It meets every target with margin and needs only datasheet-backed motor data:
* flight time is 2x A's;
* T/W is 5.2;
* 1.38 kg is inside 1.2-1.5 kg;
* full-throttle current is 4 x 41.3 A = 165 A, 85 % of the battery's 195 A rating;
* the 2-blade 7042 is about 9 % more efficient than the 3-blade 7040 at hover;
* hover sits at about 35 % throttle, where the F90 is at about 6.8 g/W (the Emax was at about 3 g/W).

**What C costs:**
* +127 g;
* a bigger footprint: 0.492 m vs 0.40 m. The flight-width rule (footprint + 2 x 0.25 m) becomes 0.992 m, so lab4's
  1.0 m doors pass with only **8 mm** to spare. A new check enforces it (`flight width fits a 1.0 m door`);
* props 1.7 cm clear of the legs (was 2.3 cm), still checked.

**Li-ion (D)** is the long-endurance path: about 15 min with payload. It needs the mass target relaxed to about
1.6 kg, and its 45 A limit leaves only T/W 2.2. Not adopted.

**Sources:**
* T-Motor F90 KV1300 test table (HQ 70403, GF 7042, ~24 V): [T-Hobby / LIGPOWER F90 page](https://www.ligpower.com/product/f90-fpv-motor.html).
  Its 30 % row (353 g, 51.97 W, 6.80 g/W) matches the T-Motor store listing.
* Other motors considered: [iFlight XING2 2809 1250KV](https://www.readymaderc.com/products/details/86752-iflight-xing2-2809-fpv-motor-unibell-1250kv)
  (60.7 g, 8-inch class; its manual PDFs would not load). [Molicel P42A](https://www.18650batterystore.com/products/molicel-p42a):
  4.2 Ah, 45 A, about 67-70 g.
* [Tyto F90 + 7042 test](https://database.tytorobotics.com/tests/xmre/tmotor-f90-1300kv-with-gemfan-7042x2): its data
  is rendered client-side and could not be read.
