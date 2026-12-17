# Equinox engine braking v2: lift on the closing cue (design, TASK-322)

Status: implemented (TASK-331), see §7. Replaces the "lift far before a stop" idea of
`stop_coast_design.md` as the main route; that one stays for stops with no lead (red lights).

## 1. What the 12-16 drives show
Drives 0000000a, 0b, 0d, 0f and 10 (12-16), longitudinal engaged 94 min, 74 km, up to 109 km/h.
Script: scratchpad `eb_redesign.py` (not in the repo), run on the comma 3 while parked.

- The driver pressed the brake **320 times** while openpilot drove the pedal (3.4 per minute).
  - 128 of them took off less than 5 km/h, and 86 lasted under 2 s: short corrections, not stops.
  - The median driver deceleration was **0.54 m/s²**.
  - Engine braking alone is weaker than that. The coast learner's grade-corrected curve on the car
    (`EquinoxCoastLearn`, 12-17):

    | Speed (km/h) | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 |
    |---|---|---|---|---|---|---|---|---|---|
    | Coast decel (m/s²) | 0.14 | 0.30 | 0.54 | 0.40 | 0.20 | 0.30 | 0.30 | 0.24 | 0.18 |
    | Samples | 331 | 1156 | 524 | 864 | 715 | 570 | 365 | 280 | 177 |

    The earlier 0.43-0.50 (TASK-195) was the 30-40 km/h range only. Above 50 km/h it is 0.2-0.3, about
    half the median press.
  - So lifting earlier cannot replace these presses. It takes some of the slowing off them: a lift
    about 1.5 s early sheds roughly 1-2 km/h before the driver brakes.
  - 106 presses took off 10 km/h or more; 28 ended in a stop.
- When the driver braked:
  - A lead was there in 270 of 320 (84%).
  - We were closing on that lead by more than 3 km/h in **159 of 270 (59%)**. The lead was itself
    slowing hard (aLeadK below -0.5 m/s²) in only 66, so the stronger cue is closing speed, not lead
    deceleration.
  - The pedal was still pressed (over 0.05) in 195 of 320. In 96 the planner was still asking for
    acceleration.
  - Among the 106 real slowdowns, the pedal had been at zero for 1 s or more before the brake in only 30.
- Changing what the planner assumes about braking (MPC COMFORT_BRAKE 2.5 → 1.2 m/s², checked with a
  kinematic stand-in for the MPC lead cost) helps little.
  - Mean brake work taken off the driver in real slowdowns went from 12% to 15%.
  - Lifts with no brake after them rose about 20%.
  - The MPC also needs a regenerated solver for it, so it is not worth it on its own.
- The earlier "lift before a stop" shadow (TASK-268/278) found most stops only once the driver was
  already braking: they were stops behind a lead that slowed down.

## 2. The change
The engine brake should do the job the driver now does with light brake taps. It cannot do it the
way things are, because the pedal comes off too late and too slowly:
- `calc_pedal_command` gives zero pedal only once the request is below about -0.25 m/s². Above that,
  a small negative request leaves some pedal pressed.
- The soft fall in `equinox_pedal_limit` lowers the pedal at only 0.6 /s. It skips this only for a
  request under -0.5, a lead closing faster than 1 m/s, or speeds under 8 km/h.
- The PID integrator holds the pedal up while the plan starts asking for less.

**Lift on the closing cue** (new, in the planner and carcontroller, setting `EquinoxEngineBrake`):

1. **Cue.** The pedal goes to zero at once (accel_max 0, no soft fall, integrator clamped at 0 or
   below) when any of these holds:
   - **Closing:** a lead with modelProb ≥ 0.5, closing speed vEgo - vLead ≥ 1.0 m/s, and time gap
     dRel / vEgo ≤ 3.0 s. These are starting values: the log-only step picks them.
   - **Lead slowing:** aLeadK ≤ -0.5 m/s² with the lead within 2.5 s.
   - **Plan slowing:** the longitudinal plan's own acceleration over the next 1.0 s averages ≤ -0.15 m/s².
     This catches the MPC's own wish to slow, which the PID now smooths away.
   - **Driver-brake prediction:** the model's `meta.disengagePredictions.brakePressProbs` for the
     next 4 s is ≥ 0.6. Start with 0.6; the log-only step decides between 0.5 and 0.6. This is the
     nearest thing to the lead's brake lights: the model has no brake-light output (see §6).
   - **Stop ahead with no lead:** the model stop from `equinox_stop_coast.py` within the balance lift
     distance (the existing shadow).
2. **Hold while the cue lasts.** Pedal zero, engine braking at 0.4-0.5 m/s².
3. **Release** (the pedal comes back through the normal rise limit, MID scale) when:
   - closing speed falls below 0.3 m/s, or the lead pulls away (vLead - vEgo > 0.5 m/s), for 0.5 s, or
   - no cue for 1.0 s, or
   - the driver presses the gas, or
   - we are already 8 km/h or more under the lead's speed with the gap opening. This is the guard
     against holding up the car behind.
4. **Do not lift:**
   - below 15 km/h (launch and creep stay as they are),
   - in a curve the curve controller is slowing for (it already lifts),
   - when there is no lead and no plan or stop cue (plain cruise is unchanged).

Why the car behind should not notice:
- The cue is almost always a car ahead that is closing or slowing, so traffic is already slowing.
- Engine braking (≤ 0.5 m/s²) is softer than the driver taps it replaces (median 0.54).
- The release rule stops us from falling more than 8 km/h behind an opening lead.

## 3. Rollout
1. **Log only.** A shadow in the planner, like `EquinoxStopCoastShadow`, writes one line per cue
   episode to `engine_brake.jsonl` and changes nothing. Each line records:
   - which cue fired, its start speed, and the time gap;
   - how long the cue lasted;
   - whether the driver braked within 5 s, and how hard;
   - whether the gap kept closing after the cue ended (a cue that ended too early);
   - for cues the driver did not follow with a brake, the speed the lift would have cost (a lift with
     no brake after it).

   Targets for the next drive:
   - the cue fires 1 s or more before at least half of the presses that take off 10 km/h or more;
   - lifts with no brake after them, under 10 per 10 min;
   - median speed cost per lift with no brake after it, 2 km/h or less.
2. **Pedal only, relaxed.** Act only on closing ≥ 1.5 m/s and the stop cue. Check the press count and
   pedal flutter.
3. **Full cue set** after the owner approves.

## 4. Numbers for the setting
`EquinoxEngineBrake`: 0 off, 1 log only (default for step 1), 2 relaxed, 3 normal. It is separate from
`EquinoxStopCoast`, which can stay at log only.

## 5. Open points
- The closing threshold trades early lifts against lifts with no brake after them. The kinematic
  stand-in already counted 27-33 such lifts per 10 min, which is too many. That count is rough because
  the MPC lead cost is soft, and the log-only step measures the real one.
- About half the driver presses come with the lead at our speed and a time gap of about 1.8 s
  (167 presses, median gap 17 m). These are likely reactions to brake lights. The closing cue cannot
  see them until the lead's speed drops, so they will stay with the driver.

## 6. Lead brake lights → the model's brake prediction (TASK-328)
The model cannot report a lead's brake lights. The closest signal it has is
`modelV2.meta.disengagePredictions.brakePressProbs`, the chance that a human driver would press the
brake within 2/4/6/8/10 s. It is learned from human driving, so brake lights count in it. Script:
scratchpad `brakeprob.py`. 12-16 drives, 94 engaged min, 320 driver presses (164 with the lead at our
speed ±5 km/h, 106 that took off 10 km/h or more).

"Ahead" counts presses where the signal was on for 1 s or more before the driver pressed. A false lift
is the signal coming on with no driver press in the next 5 s.

| Signal | Ahead, all presses | Ahead, lead at our speed | Ahead, ≥10 km/h | Median lead | False lifts / 10 min | Time on |
|---|---|---|---|---|---|---|
| brake within 4 s ≥ 0.4 | 118 (37%) | 49 (30%) | 54 (51%) | 1.6 s | 15.3 | 9.0% |
| brake within 4 s ≥ 0.5 | 92 (29%) | 35 (21%) | 45 (42%) | 1.4 s | 8.8 | 6.2% |
| brake within 4 s ≥ 0.6 | 64 (20%) | 20 (12%) | 33 (31%) | 1.0 s | 4.3 | 4.1% |
| brake within 2 s ≥ 0.4 | 74 (23%) | 29 (18%) | 36 (34%) | 1.2 s | 6.6 | 4.9% |
| model lead accel ≤ -0.5 | 56 (18%) | 14 (9%) | 33 (31%) | 1.2 s | 6.7 | 4.1% |
| brake within 4 s ≥ 0.4, or lead accel ≤ -0.5 | 128 (40%) | 52 (32%) | 59 (56%) | | | |

The other signals never fired on 12-16:
- brakeDisengageProbs (median 0.01 at a press)
- brake3MetersPerSecondSquaredProbs
- hardBrakePredicted

Result:
- The prediction finds 1 in 5 to 1 in 3 of the "lead at our speed" presses about 1-1.6 s early, and
  about half of the real slowdowns.
- A false lift costs about 1-2 s of engine braking, roughly 2 km/h.
- At ≥ 0.6 that happens about 4 times per 10 min, at ≥ 0.5 about 9.
- Worth adding as a cue next to the closing cue. It will not replace the driver's own reaction to
  brake lights.

## 7. Implementation (TASK-331)
- **Planner** (`frogpilot/controls/lib/equinox_engine_brake.py`, called from `frogpilot_planner.py`):
  - finds the cues and decides lift / release;
  - publishes `frogpilotPlan.equinoxEngineBrakeLift` and `equinoxEngineBrakeCue`;
  - writes one line per lift to `/data/log/equinox/engine_brake.jsonl` (also at Log Only);
  - if the module fails, it turns off for the rest of the drive and never lifts.
- **controlsd:** while the lift is set, and the plan is alive with long active, it caps the PID output
  at -0.6 m/s².
  - `calc_pedal_command` then gives zero pedal at once, and the soft fall is skipped (request ≤ -0.5).
  - The PID anti-windup holds the integrator where it was.
  - On release the pedal comes back through the normal rise limit.
  - The pedal code (carcontroller) is unchanged.
- **Setting** `EquinoxEngineBrake` (Longitudinal settings, comma pedal only): 0 Off, 1 Log Only,
  2 Relaxed (default), 3 Normal, 4 Auto.

| Level | Closing | Time gap | Lead braking | Brake prediction (4 s) | Plan slowing |
|---|---|---|---|---|---|
| Relaxed (Auto while congested) | ≥ 1.5 m/s | ≤ 2.5 s | ≤ -1.0 within 2.0 s | ≥ 0.85 | off |
| Normal / Log Only / Auto | ≥ 1.0 m/s | ≤ 3.0 s | ≤ -0.5 within 2.5 s | ≥ 0.8 | ≤ -0.6 |

Until 2026-12-17 brake prediction was 0.7 / 0.6 and the plan cue -0.3 (see the 12-17 replay below).

Release, at every level: no cue for 1 s, the lead pulling away by 0.5 m/s for 0.5 s, 8 km/h under the
lead's speed, gas, or below 15 km/h.

**Open-loop replay of the 12-16 drives** (94 engaged min). The real car would slow while lifted, so the
lifts here run longer than they would on the road.

| | Relaxed | Normal (plan cue at -0.15) |
|---|---|---|
| Lifts / 10 min | 23.5 | 34.9 |
| No driver brake within 5 s / 10 min | 7.2 (~2 km/h each) | 13.6 |
| Time lifted | 11% | 32% |
| What started the lift | brake prediction 134, closing 74, lead braking 13 | plan 117, closing 92, brake prediction 68, lead braking 51 |
| Driver brake after the lift start | median 1.2-2.3 s | median 2.9-3.4 s |

Normal's plan cue was moved to -0.3 after this run. That value has not been replayed yet.

**12-17 drives** (150 min, real lifts at 0.7 / 0.6 and -0.3; TASK-352). The driver pressed the gas during
31 of 216 lifts, 13 of the 35 that brake prediction started. Replayed through `EquinoxEngineBrake`:

| Brake prediction (relaxed / normal), plan cue | Gas during a lift | Driver brake within 5 s after a lift |
|---|---|---|
| 0.7 / 0.6, -0.3 (before) | 26 | 88 |
| 0.85 / 0.8, -0.3 | 24 | 76 |
| 0.85 / 0.8, -0.6 (now) | 13 | 74 |
| both cues off | 8 | 66 |

Raising brake prediction alone mostly hands the same lifts to the plan cue, which fires in the same
moments, so both moved.

**Congestion (2026-12-17, TASK-369).** In stop-and-go the closing cues fire on a queue that moves again a
moment later. On the 12-17 drives (292 lifts) 38 of the 65 lifts made while the 2 min mean speed was under
20 km/h ended in a gas press (58%), against 30 of 227 elsewhere (13%). `CongestionDetector` tracks that mean
(enter under 20 km/h, leave over 25 km/h). A fifth level, **Auto** (4), runs the Normal cues and, while
congested, the Relaxed ones; Normal itself is unchanged. The lift log gets `cong`. Replay through
`EquinoxEngineBrake`:

| | Gas during a lift | Driver brake within 5 s after a lift |
|---|---|---|
| Normal | 62 | 132 |
| Auto (Normal, Relaxed cues while congested) | 51 | 125 |
| Relaxed all the time | 45 | 108 |
