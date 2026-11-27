# Knee servo / leg geometry trade study (2026-11-27, CPU only)

> **Decision (user, 2026-11-27):**
> * knees -> **KST X15-1809**, now in robot.yaml at 22 kg.cm @ 7.4 V = 2.16 N.m (conservative, the same rating as the
>   hip-pitch entry);
> * hip yaw stays **KST X12-508**, and the leg sequence changes instead (see "Hip yaw: the body-shift sequence" at the
>   end).
> * Margins with robot.yaml as committed (offline checks, estimates):
>   * knee 3.1x standing / 2.3x with a leg lifted;
>   * hip yaw 5.3x / 3.9x;
>   * hip pitch 1.8x / 1.3x (open risk, under the 2x target);
>   * 1476 g, T/W 4.84 with 100 g, hover 6.0 min.
> * The tables below were made BEFORE that change, with the first (support-yaw) sequence. The X15-1809 row there uses
>   24 kg.cm @ 8.4 V.

**Why:** in the Gazebo claw runs the loaded knee (KST X12-508, 0.61 N.m) sat at its effort cap while the robot was
just **standing**, so the one-leg-at-a-time pose change faulted in its first phase. **Target:** knee rated torque
>= 2x the worst case **at stand AND with one leg lifted**. robot.yaml is **not changed**: every variant is a modified
copy run through the same xacro + offline checks (`scripts/knee_trade_study.py`, reproducible).

## Load model (estimates, calibrated on Gazebo)

* **Feet are friction-locked.** A standing foot carries its vertical load N and a horizontal force up to mu N in any
  direction. Worst-case joint torque = N x (horizontal lever + mu x vertical lever). With the tibia vertical, the knee
  load is mu N x tibia length; the old check assumed no horizontal force (45 % of the rating).
* **4 feet:** N = 1.5 x W/4. The 1.5 is an estimate, chosen so the empty stand case gives the 0.61 N.m that Gazebo
  measured. **1 leg lifted:** N from 3-foot statics (CoM from the URDF composite, neighbours support-shifted 0.25 rad,
  lifted foot 0.2 rad), x 1.2 dynamic factor (estimate).
* mu 1.0: estimate; it is the Gazebo foot value, and rubber on a floor is 0.8-1.0. W includes the 100 g payload (the
  claw mission re-poses holding the object). Torques at the 8.4 V servo bus.
* **Tags:**
  * servo torque and mass: **datasheet** (KST spec sheets);
  * prices: **retailer listings** (Nov 2026; stock varies, several are backordered);
  * every load, margin and geometry number: **estimate** (model above). T/W and hover time use the budget's measured
    thrust table (**testbench**) plus the estimated component masses.

## Candidates (datasheet)

| knee servo | torque @ 8.4 V | mass | price (USD) | fit | source |
|---|---|---|---|---|---|
| KST X12-508 (now) | 6.2 kg.cm = 0.61 N.m | 20 g | ~40 | - | datasheet; Amain / HeliDirect |
| KST X12-708 (brushless) | 9.3 kg.cm = 0.91 N.m | 20 g | ~60 | same 12 mm case: drop-in | datasheet (KST tech spec); AIFitLab (backordered) |
| KST X15-908 | 9.2 kg.cm = 0.90 N.m | 40 g | ~75 | 15 mm case | datasheet (KST pdf); BuddyRC |
| KST X15-1809 (brushless) | 24 kg.cm = 2.35 N.m | 45 g | ~90 | 15 mm case = the hip-pitch servo already used | datasheet (KST tech spec); AIFitLab / reach.dog |

## Results (all estimates except where tagged above)

| variant | knee rating N.m | knee worst: stand / 1 leg lifted N.m | margin stand / lifted | >= 2x both | mass g | T/W (100 g) | hover min (100 g) | servo cost USD | foot radius m | land tip angle deg | 3-foot CoM margin cm | claw tip land / crouch reach / tall housing cm | offline checks failing |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A0 now: X12-508, tibia 0.12 | 0.61 | 0.65 / 0.93 | 0.94x / 0.66x | no | 1376 | 5.16 | 6.5 | +0 | 0.159 | 36 | 2.0 | 5.4 / 0.7 / 15.9 | - |
| A: KST X12-708 | 0.91 | 0.65 / 0.93 | 1.40x / 0.98x | no | 1376 | 5.16 | 6.5 | +80 | 0.159 | 36 | 2.0 | 5.4 / 0.7 / 15.9 | - |
| A: KST X15-908 | 0.90 | 0.69 / 0.98 | 1.31x / 0.92x | no | 1456 | 4.90 | 6.1 | +140 | 0.159 | 37 | 2.0 | 5.4 / 0.7 / 15.9 | - |
| A: KST X15-1809 | 2.35 | 0.70 / 1.00 | 3.38x / 2.36x | **yes** | 1476 | 4.84 | 6.0 | +200 | 0.159 | 37 | 2.0 | 5.4 / 0.7 / 15.9 | - |
| A+: X15-1809 knees AND hip yaw | 2.35 | 0.74 / 1.06 | 3.18x / 2.22x | **yes** | 1576 | 4.55 | 5.4 | +400 | 0.159 | 37 | 2.0 | 5.4 / 0.7 / 15.9 | total mass (no payload) |
| B1: tibia 0.08 (fingers 0.06) | 0.61 | 0.43 / 0.62 | 1.40x / 0.98x | no | 1376 | 5.16 | 6.5 | +0 | 0.159 | 45 | 2.0 | 1.4 / -3.3 / 11.9 | claw tip above floor (stand), claw tip above floor (land), claw reach to floor (crouch), claw housing above floor (tall pose) |
| B2: tibia 0.08, fingers 0.03 | 0.61 | 0.43 / 0.62 | 1.40x / 0.98x | no | 1376 | 5.16 | 6.5 | +0 | 0.159 | 45 | 2.0 | 4.4 / -0.3 / 11.9 | claw reach to floor (crouch), claw housing above floor (tall pose) |
| B3: femur 0.06 (narrower, more upright) | 0.61 | 0.65 / 0.94 | 0.94x / 0.65x | no | 1376 | 5.16 | 6.5 | +0 | 0.139 | 33 | 1.6 | 5.1 / 1.6 / 14.5 | claw reach to floor (crouch), claw housing above floor (tall pose) |
| C1: X12-708 + tibia 0.08, fingers 0.03 | 0.91 | 0.43 / 0.62 | 2.10x / 1.47x | no | 1376 | 5.16 | 6.5 | +80 | 0.159 | 45 | 2.0 | 4.4 / -0.3 / 11.9 | claw reach to floor (crouch), claw housing above floor (tall pose) |
| C2: X12-708 + tibia 0.06, fingers 0.02 | 0.91 | 0.33 / 0.47 | 2.80x / 1.96x | no | 1376 | 5.16 | 6.5 | +80 | 0.159 | 51 | 2.0 | 3.4 / -1.3 / 9.9 | claw tip above floor (stand), claw tip above floor (land), claw reach to floor (crouch), claw housing above floor (tall pose) |

Columns:
* "claw tip land / crouch reach / tall housing" are the offline claw checks: land >= 4 cm, crouch reach <= 1.5 cm
  and >= 0, tall housing >= 15.5 cm.
* "3-foot CoM margin" is the distance from the CoM to the nearest support edge with one leg lifted.
* "land tip angle" is the tip-over angle over the nearest adjacent-feet edge, in the land pose.

**Other joints in the same model** (not part of the target, but they matter for the same pose change):

| variant | hip pitch (rating) | hip yaw (rating) |
|---|---|---|
| A0 now: X12-508, tibia 0.12 | 1.15 / 1.64 (2.16) | 0.54 / 0.77 (0.61) |
| A: KST X12-708 | 1.15 / 1.64 (2.16) | 0.54 / 0.77 (0.61) |
| A: KST X15-908 | 1.21 / 1.73 (2.16) | 0.57 / 0.81 (0.61) |
| A: KST X15-1809 | 1.22 / 1.75 (2.16) | 0.58 / 0.82 (0.61) |
| A+: X15-1809 knees AND hip yaw | 1.30 / 1.86 (2.16) | 0.62 / 0.87 (2.35) |
| B1: tibia 0.08 (fingers 0.06) | 0.93 / 1.33 (2.16) | 0.54 / 0.77 (0.61) |
| B2: tibia 0.08, fingers 0.03 | 0.93 / 1.33 (2.16) | 0.54 / 0.77 (0.61) |
| B3: femur 0.06 (narrower, more upright) | 1.02 / 1.48 (2.16) | 0.43 / 0.62 (0.61) |
| C1: X12-708 + tibia 0.08, fingers 0.03 | 0.93 / 1.33 (2.16) | 0.54 / 0.77 (0.61) |
| C2: X12-708 + tibia 0.06, fingers 0.02 | 0.82 / 1.17 (2.16) | 0.54 / 0.77 (0.61) |

* support yaw 0.00 rad (X15-1809 knees): knee lifted 1.13 N.m, hip yaw lifted 0.93 N.m, 3-foot CoM margin -0.3 cm
* support yaw 0.25 rad (X15-1809 knees): knee lifted 1.00 N.m, hip yaw lifted 0.82 N.m, 3-foot CoM margin 2.0 cm
* support yaw 0.40 rad (X15-1809 knees): knee lifted 0.94 N.m, hip yaw lifted 0.77 N.m, 3-foot CoM margin 3.2 cm

## What the numbers say

1. **Only a stronger knee servo reaches 2x at both points.** The KST X15-1809 gives 3.4x standing and 2.4x with a leg
   lifted.
   * The drop-in X12-708 gets 1.4x / 1.0x.
   * The X15-908 is heavier and no stronger, so it is dominated.
2. **Geometry alone cannot do it without breaking the claw.** Knee load scales with tibia length.
   * A 0.08 m tibia brings it to 0.43 / 0.62 N.m: still only 1.4x / 1.0x on the X12-508.
   * The body drops 4 cm. The claw then fails its offline checks: the tip is 1.4 cm above the floor in the land pose
     with 6 cm fingers. Shorter fingers fix that, but the crouch reach goes negative and the tall pose loses 4 cm
     (11.9 < 15.5 cm), so the 15 cm objects are lost.
   * A shorter femur (more upright) does not help the knee in this model (0.94x). It shrinks the footprint and the
     3-foot margin.
3. **A combination is not enough either.** X12-708 + 0.06 m tibia gives 2.8x / 1.96x, just under target, and it
   fails four claw checks.
4. **New risk found by the same model: the hip-yaw servos (X12-508) are also under-sized with a leg lifted.**
   * 0.82 N.m worst against 0.61 N.m rated, and the support shift yaws exactly those loaded legs.
   * The hip-pitch servos are at 1.75 N.m against 2.16 N.m rated: 1.2x, above 1x but below the 2x target.
   * A larger support shift lowers both a little (0.4 rad: knee 0.94 N.m, yaw 0.77 N.m) and widens the CoM margin to
     3.2 cm.
5. Upgrading hip yaw as well (A+) costs another 100 g:
   * 1576 g, over the 1.5 kg mass target in the offline checks;
   * T/W 4.55;
   * hover 5.4 min, still >= 5 min.

## Recommendation

**Option A: KST X15-1809 on the four knees (the hip-pitch part), geometry unchanged.**
* It meets the target: **3.4x standing, 2.4x with a leg lifted**.
* All offline checks still pass.
* The cost: +100 g (1476 g), T/W 5.16 -> **4.84**, hover with 100 g 6.5 -> **6.0 min**, +4 x ~50 = **+$200**.
* One servo type for the pitch and knee joints simplifies spares.
* Geometry changes break the claw's reach for no torque win that is big enough.

**Before Gazebo, decide the hip yaw** (finding 4). Choose one:
* (a) also X15-1809, which needs the mass target raised to about 1.6 kg;
* (b) keep the X12-508 and cut the yaw load: a smaller support-shift slide, or yaw the neighbours while the lifted
  foot still touches the floor;
* (c) accept 1.3x as a risk and measure it in Gazebo.

Nothing here has run in Gazebo. The friction and uneven-share factors are estimates calibrated on one Gazebo
observation.

Sources:
* [X15-1809 technical specification](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X15-1809_Technical_Specifcation..pdf),
  [AIFitLab](https://aifitlab.com/products/kst-x15-1809-servo-motor), [reach.dog](https://reach.dog/shop/unmanned-rc/products/kst-x15-1809-v8-0-brushless-hv-mini-swash-plate-cyclic-servo-24kgf-cm-0-07sec-for-rc-helicopters),
  [Amain](https://www.amainhobbies.com/kst-x151809-mini-digital-metal-gear-high-voltage-servo-kstx15-1809/p1445140)
* [X12-708 technical specification](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X12-708_Technical_Specifcation.pdf),
  [AIFitLab](https://aifitlab.com/products/kst-x12-708-servo-motor)
* [X15-908 datasheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X15-908.pdf),
  [BuddyRC](https://www.buddyrc.com/products/kst-x15-908-digital-servo-8-4v-0-08s-9-20kg-cm-127oz-in)
* [X12-508 datasheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X12-508-2022411-101131322.pdf),
  [Amain](https://amainhobbies.com/kst-x12508-micro-digital-metal-gear-servo-kstx12-508/p700412),
  [HeliDirect](https://helidirect.com/products/kst-x12-508-micro-coreless-hv-servo-1)


## Hip yaw: the body-shift sequence (after the decision)

**Why the support-yaw sequence overloaded hip yaw.** To keep the CoM inside the 3-foot support, it yawed the two
LOADED neighbour legs 0.25 rad. A planted, loaded foot that is yawed slides, and the hip-yaw servo then carries the
full friction torque: mu N x 0.1 m = 0.82 N.m worst, against a 0.61 N.m rating.

**The new sequence (`leg_sequence.mode: body_shift`).**
* All four feet stay planted while inverse kinematics moves the BODY 4 cm away from the leg that will lift.
* No planted foot slides, so a hip-yaw servo only holds. The model gives a holding allowance of 0.2 x mu N
  (estimate, for servo tracking error). Gazebo standing showed hip-yaw position errors of about 0.0003 rad, i.e.
  about zero twist load.
* The CoM margin rises from 2.0 to 3.3 cm. The knee and hip-pitch loads also drop a little, because the loads are more
  even.

| sequence (X15-1809 knees, 100 g) | hip yaw worst, 1 leg lifted | hip yaw margin | knee lifted margin | hip pitch lifted margin | CoM margin |
|---|---|---|---|---|---|
| support yaw 0.25 rad (old) | 0.82 N.m | 0.74x | 2.17x | 1.23x | 2.0 cm |
| body shift 3 cm | 0.16 N.m | 3.8x | 2.21x | 1.28x | 2.4 cm |
| **body shift 4 cm (chosen)** | **0.16 N.m** | **3.9x** | **2.31x** | **1.35x** | **3.3 cm** |

All are estimates (`gurdy4_core/leg_load.py`; offline checks `hip_yaw rating / friction load`). **Sensitivity:**
hip yaw stays >= 2x up to a holding allowance of 0.38 x mu N and >= 1x up to 0.76 x mu N. If Gazebo shows planted
feet creeping more than that, upgrade the hip yaw servo after all. **Open risk:** hip pitch with a leg lifted is
1.35x, above its rating but below the 2x target.
