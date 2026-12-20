# Bench validation — duty-cycle stall watchdog (no current sensing)

Status: **written, not executed.** No hardware exists yet (agreed 2026-12-20).
This procedure is ready to run the day a bench hand exists. It validates the
duty-cycle watchdog fallback in `MotorCurrentGuard::updateDuty`
(`firmware/lib/jensen_core/jensen/current.cpp`), which is the only stall
detection available on the reference board: all seven `kPinMotorCurrent` pins
are `-1` (no ACS712-class amplifiers populated), so `presentMask = 0` and the
current-based path is inert.

Derived from firmware at commit `142c825` (158/158 host tests, including
`controller_duty_cycle_stall_detects_stalled_servo_without_current_sense`).
If the firmware moves, re-derive the numbers in §3–§4 before trusting this
document.

**Never run this on a person. Bench only, unloaded and restrained hand,
accessible emergency power cut** (same rules as `verification/README.md`).

---

## 1. What is being validated

Per digit, every 10 ms control tick the controller computes the *commanded*
duty from the previous tick's output pulse:

```
duty = (pulseUs - 500) / 2000        (pulseUs = 0 when de-energised)
```

and feeds it to the watchdog. The watchdog trips when:

- `duty >= stallDutyThreshold` (default **0.85**, i.e. pulse ≥ **2200 µs**)
- continuously for `stallTimeThreshold` (default **1.0 s**)
- while the servos are energised (`drivesServos()`: Active, Hold, Calibrating,
  Fault, Idle — not Boot/SelfTest/SafeTorqueOff)
- and the digit has no current sensor fitted (`presentMask` bit clear).

On trip (`stalled = true`, `stallCount++`):

- the digit's output pulse is cut to 0 µs (`updateOutputs`), rail stays enabled;
- the digit is locked (`setLocked(hold || stalled)`);
- `kFaultMotorStall` (bit 9, `flt = 0x0200`, name `motor_stall`) is set — a
  **warning**, not severe: mode goes to `fault` (LED double-blink), the hand
  keeps working, other digits keep their pulses;
- **the latch is permanent**: `updateDuty` returns early while `stalled`.
  There is no auto-clear, because once the pulse is zeroed the duty signal no
  longer reflects load — an auto-clear would fire immediately after the pulse
  cut and the servo would re-stall in a cycle (rationale in `current.cpp`).

### Recovery paths (all of them, verified in code at 142c825)

| Path | Clears the latch? | Notes |
|:--|:--|:--|
| Power cycle or `reboot` (CLI → `ESP.restart()`) | **yes** | `begin()` → `resetMotion()` → `current_[i].reset()`. After restart the hand waits for the wearer (SOS LED) until a 4 s very-long press / display button. |
| `park on` / `park off`, fault clearing, muscle activity, `open`/`aperture` commands | no | documented conservative behaviour |
| **Any config commit** (`set …`, `load`, `defaults`, `side`, `cal digit …` + `save`) | **yes — side effect** | `applyConfig` → `configureFromConfig` → `guard.configure()` calls `reset()` whenever the digit has no current sensor. Console-only (no wearer path), but the bench operator must know it exists and the team should decide whether it is intended. Trial P7 below exercises it. |

`stallCount` is reset by `reset()` and exists in `HandTelemetry`
(`motorStallCount[]`) — but it is **not emitted** in the `T,` telemetry line
or in `status`, so trip counts are not observable over the wire (see §6).

---

## 2. Requirements (hardware, setup, instrumentation)

Minimum to execute:

1. **Controller**: ESP32 dev board (esp32dev) with the Jensen forearm board v1
   (or equivalent: ESP32 + PCA9685 @ 0x40 on I2C GPIO 21/22 @ 400 kHz, `/OE`
   GPIO 27, rail enable GPIO 26). Firmware ≥ `142c825`
   (`pio run -e esp32dev -t upload`). The PCA9685 must answer register
   read-backs — the firmware treats a `MODE1`/`PRE_SCALE` mismatch as a servo
   bus fault and parks the hand.
2. **Servos**: the fitted type. CAD models SG90 on the fingers (~0.65 A stall);
   the board/firmware were written for MG996R-class (~2.5 A stall). Size the
   supply and the current limit for what is actually fitted.
3. **Servo rail supply**: current-limited bench supply, 5–6 V (SG90) or 6 V
   (MG996R), ≥ 1000 µF bulk capacitance, common ground with the ESP32. Set the
   limit near the expected aggregate stall current so the supply, not the
   servo, absorbs a seized digit.
4. **Battery sense**: present a pack-equivalent voltage at GPIO 34 (a real 2S
   LiPo, 7.4–8.4 V, is simplest). A dead or floating divider reads as
   `battery_critical` → severe → the hand parks and never reaches Active.
5. **Wearer-resume actuator**: the mode button on GPIO 4 (active-low,
   internal pull-up) for the 4 s very-long press, or the Nextion display park
   button. Nothing else resumes the hand after a restart.
6. **Serial console**: USB, 115200 8N1.
7. **Restraint fixtures**: rigid blocks/clamps that stop one digit's travel
   (bearing on the finger link, not the tendon path), hand supported and
   unloaded otherwise; a second position for a two-digit simultaneous trial.
8. **Host**: Python 3 + pyserial;
   `python firmware/tools/jensen_monitor.py <port> --hz 20 --csv <session>.csv`
   (or any serial terminal). The CSV is the evidence artifact.
9. **EMG inputs must sit at a known rest state.** Floating ADC pins against a
   stored calibration can read as muscle activity, which overrides console
   aperture commands and can drive the hand on its own. Either fit the
   electrodes, run `cal emg` with the arm at rest, and verify `ef`/`ee` ≈ 0
   in telemetry, or leave the electrodes disconnected **and** accept that the
   aperture command can be disturbed by ADC noise (check `ef`/`ee` before
   every trial).
10. **FSRs** (if fitted): `cal fsr` with the hand touching nothing, so force
    limiting does not interfere with commanded closure. Not required.

Recommended instrumentation (not minimum, but valuable):

- Oscilloscope / logic analyser probe on one servo channel: verify the
  commanded pulse width independently of telemetry, and measure the exact
  pulse-cut moment.
- DMM on the servo rail: sag at stall (validates the bulk capacitance).
- Inline ammeter or current probe on one servo channel: correlate the real
  stall current with what the duty heuristic approximates — this is the data
  that would inform a future `current.trip` setting and the populated-ACS712
  campaign.

Record per `verification/README.md`: firmware commit, device serial, operator,
UTC time, instrument IDs and calibration dates.

Note on the campaign JSON: `stall_trials` in `verify_campaign.py` is gated on
**fitted current channels** with a 300 ms latency limit. The duty watchdog has
no current channel and a ~1 s window, so its results do **not** belong in
`stall_trials`; they are recorded in this procedure's own evidence table (and
a `duty_watchdog_trials` schema extension would be needed for machine
checking — recommendation only, see §7).

---

## 3. Expected values

### 3.1 Pulse and duty formulas

For a digit calibrated `openUs`/`closedUs` with guards `minUs`/`maxUs`
(guards are the marked endpoints ± 40 µs after `cal digit … save`, clamped
500–2500):

```
pulse(closure) = clamp(round(lerp(openUs, closedUs, closure)), minUs, maxUs)
duty           = (pulse - 500) / 2000
trip pulse     = 500 + 2000 × stallDutyThreshold        (default: 2200 µs)
```

The watchdog sees the **previous tick's** output pulse (one 10 ms tick of
lag), and only while energised.

### 3.2 Grip closure targets (from `grip.cpp`, full closure, aperture = 1)

| Grip | thumb | thumb_rot | index | middle | ring | pinky |
|:--|--:|--:|--:|--:|--:|--:|
| power  | 0.90 | 0.58 | 1.00 | 1.00 | 1.00 | 1.00 |
| pinch  | 0.70 | 0.85 | 0.78 | 0.22 | 0.22 | 0.22 |
| tripod | 0.72 | 0.80 | 0.75 | 0.75 | 0.26 | 0.26 |
| key    | 0.80 | 0.05 | 0.85 | 0.90 | 0.90 | 0.90 |

At aperture 0 the power grip targets {0.10, 0.55, 0, 0, 0, 0}; `rest` ignores
aperture with {0.08, 0.35, 0.12, 0.14, 0.16, 0.18} (always sub-threshold).

### 3.3 Worked example — factory placeholder endpoints, right hand

Defaults: grasp digits open 1200 / closed 1800 µs, guards 1100–1900;
`thumb_rot` reversed (open 1800 / closed 1200); wrist disabled (pulse 0).
PCA9685 channels: 0 thumb · 1 thumb_rot · 2 index · 3 middle · 4 ring ·
5 pinky · 6 wrist. Telemetry stall-mask bits: thumb 0x01, thumb_rot 0x02,
index 0x04, middle 0x08, ring 0x10, pinky 0x20, wrist 0x40.

Power grip, full closure:

| Digit | ch | closure | pulse µs | duty | trips at default 0.85? | trips at 0.60 (test value)? |
|:--|--:|--:|--:|--:|:--|:--|
| thumb     | 0 | 0.90 | 1740 | 0.620 | no  | yes |
| thumb_rot | 1 | 0.58 | 1452 | 0.476 | no  | **no — must keep moving** |
| index     | 2 | 1.00 | 1800 | 0.650 | no  | yes |
| middle    | 3 | 1.00 | 1800 | 0.650 | no  | yes |
| ring      | 4 | 1.00 | 1800 | 0.650 | no  | yes |
| pinky     | 5 | 1.00 | 1800 | 0.650 | no  | yes |
| wrist     | 6 | —    | 0    | 0.000 | no  | no (disabled) |

**Consequence (precondition P2): with factory endpoints the maximum
commandable duty is (1840 − 500)/2000 = 0.67, so the default threshold 0.85
(pulse 2200 µs) is unreachable and the watchdog can never trip.** That is not
a watchdog failure — it is the heuristic sitting outside the calibrated pulse
range. The same holds for the README's example calibration (index 980/2050,
guards 940–2090 → max duty 0.795). A digit can only trip when its guard high
reaches the trip pulse, i.e. `max(openUs, closedUs) + 40 ≥ 500 + 2000 × T`.

### 3.4 Expected timing (defaults, power grip, `close` command)

- Aperture ramps 0 → 1 at 1.5/s (~0.7 s); grasp digits then slew at
  `speed.*` (2.2/s fingers, 2.0 thumb, 1.2 thumb_rot) toward the pose; the
  host test measured ~0.8 s for the duty to cross 0.60 in power grip.
- Trip completes `stallTimeThreshold` after duty first reaches the trip
  pulse: ≈ **1.8–2.0 s** after `close` at the default 1.0 s window (when the
  threshold is reachable); ≈ **1.3–1.5 s** with the test values
  (T = 0.60, window 0.5 s — the test needed ~300 ticks at 5 ms).
- Telemetry granularity: request `--hz 20` or higher; at the default 10 Hz a
  trip can appear up to 100 ms late in the log.

---

## 4. Procedure

P0. **Setup and baseline.**
Build/flash, wire per §2, power the ESP32 from USB, servo rail from the
current-limited supply, battery sense presented. Console: `status` → hand is
`safe_torque_off`, waiting `restart or power-on`, LED SOS. Resume with the
4 s very-long press (release any already-held button first). `status`:
mode `active`, `flt 0x0000`, all pulses within guards, `stall=0` in telemetry
(`telem on 20`). Verify `vb` ≈ pack voltage, `ef`/`ee` ≈ 0 (§2 item 9).
Record the active digit calibration (`config` → servo endpoints) and compute
§3.1 values for the actual endpoints.

P1. **Precondition check (per digit, P2 of §3.3).**
Compute trip pulse = 500 + 2000 × 0.85 = 2200 µs (default T). Compare with
the digit's guard high and the grip's max-closure pulse. If unreachable,
record "unreachable at default threshold" for that digit and continue with
P3 using whatever threshold **is** reachable — but note §6: the thresholds
cannot be changed from the CLI, so an unreachable default means the duty
watchdog is untestable on that digit without a firmware change. Do not
fabricate a pass here.

P2. **Trip + isolation trial (one digit at a time).**
Restrain the digit (§2 item 7). `close` (or `aperture 1.0`). Watch telemetry:
`p<i>` climbs toward the computed pulse, then — once duty ≥ T for the window —
`p<i>` drops to 0, `stall` gains bit *i*, `flt` gains 0x0200, mode → `fault`,
LED double-blink. `status` shows the digit at `0 us [locked]`. Confirm the
**other** digits reached their computed pulses and still respond: `aperture
0.5` moves them, their `p<j>` change. Release the restraint. Log the CSV.
Repeat for each fitted digit (channels 0–5; wrist channel 6 if fitted, using
`wrist <0..1>` to command it).

P3. **Window timing.**
From the CSV: the last sample with `p<i>` < trip pulse and the first sample
with `p<i>` = 0. Elapsed ≈ `stallTimeThreshold` + ≤ 1 tick + telemetry
granularity. With defaults expect ≈ 1.0 s ± 0.15 s between duty crossing and
pulse cut (scope on the servo line if available, for the exact cut moment).

P4. **Latch trial.**
With the digit still latched: remove the restraint, send `open` /
`aperture 0`, wait 10 s. `p<i>` must stay 0, the stall bit must stay set.
`park on` then `park off` (when not waiting) must not clear it. `status`
keeps showing `[locked]`.

P5. **Recovery trial (documented path).**
`reboot` (or power cycle). Hand comes up waiting (SOS). Resume with the 4 s
press. Verify: `stall=0`, `flt` cleared, the digit's pulse restored, and the
digit moves again on `aperture` commands. (This is the conservative recovery
the latch design intends: explicit restart + wearer consent.)

P6. **Negative controls.**
- *Sub-threshold hold*: power grip with `thumb_rot` free (duty ≈ 0.48 at
  default endpoints): hold ≥ 5 s → no stall bit, no pulse cut, no fault.
- *Rest grip*: `grip rest` → all closures sub-threshold for any sane T → no
  trips.
- *Heuristic limitation (record, do not fail)*: with the digit **unrestrained**
  but commanded above the trip pulse, the watchdog still trips after the
  window — it cannot distinguish load from command. This is the documented
  limitation in `current.h` ("a servo holding against a hard stop at high duty
  will be detected"; thermal protection is approximate). Characterise it;
  it is not a defect.

P7. **Config-commit side effect (decision input, not a pass/fail).**
Trip a digit (P2), then run any harmless config commit, e.g. `set haptics on`.
Observed in code: the latch clears (configure → reset when no current sensor),
the digit's pulse returns without a restart. Record whether this happens on
hardware. The team should decide whether this is an intended convenience or a
hole to close (§7).

P8. **Simultaneous two-digit trial.**
Restrain two digits (e.g. index + middle, as in the host test), `close`.
Both stall bits set, both pulses 0, both `[locked]`, `flt` 0x0200, remaining
digits keep pulses and control (host test:
`controller_simultaneous_motor_stalls_keep_unaffected_digits_holding`).

P9. **Evidence.**
Save the CSV, `status`/`config` transcripts, scope captures, photos of the
fixture, and fill the evidence table below. Commit as a campaign artifact per
`verification/README.md` (this procedure's results are recorded separately
from the current-channel `stall_trials` gate — see §2 note).

### Evidence table (fill per session)

| Field | Value |
|:--|:--|
| firmware commit | |
| device serial / assembly id | |
| operator / date UTC | |
| instruments (IDs, cal dates) | |
| digit calibration used (open/closed/guards per digit) | |
| stallDutyThreshold / stallTimeThreshold in force | |
| trial (P2…P8) / digit / restraint | |
| observed trip latency (s) | |
| observed pulse at trip / after (µs) | |
| stall mask / flt observed | |
| pass / fail / note | |

---

## 5. Acceptance criteria

- **A1 Baseline clean** (P0): after resume, mode `active`, `flt = 0x0000`,
  `stall = 0`, every pulse within its guard band, `vb` plausible, `ef`/`ee` ≈ 0.
- **A2 Precondition recorded** (P1): for every tested digit, trip-pulse
  reachability computed from the actual calibration; unreachable digits marked
  as such (expected at the default 0.85 threshold with typical calibrations).
- **A3 Trip** (P2): with the digit restrained and commanded above the trip
  pulse, the stall bit appears and `p<i>` → 0 within
  `stallTimeThreshold + 150 ms` of duty first reaching the trip pulse
  (tighten to +100 ms at ≥ 20 Hz telemetry).
- **A4 Isolation** (P2/P8): stalled digit `0 us [locked]`; `flt` has 0x0200;
  mode `fault`; rail stays enabled; every non-stalled digit keeps its pulse
  and responds to subsequent `aperture` commands; with two digits restrained,
  exactly those two bits set.
- **A5 Latch holds** (P4): release + `open` + 10 s + park/unpark → pulse
  stays 0, bit stays set, `[locked]` persists.
- **A6 Recovery** (P5): `reboot`/power cycle → wait → 4 s resume → `stall = 0`,
  fault cleared, digit functional again.
- **A7 No false trip** (P6): sub-threshold sustained hold (thumb_rot in power,
  rest grip) produces no stall bit, no pulse cut, no fault, over ≥ 5 s.
- **A8 Limitation characterised** (P6): unobstructed above-threshold command
  trips as expected and is recorded as the documented heuristic behaviour.
- **A9 Wrist** (P2–P6 repeated on channel 6 when a wrist is fitted).
- **A10 Side-effect recorded** (P7): the config-commit latch-clear behaviour
  is observed and logged for the team's decision (no pass/fail).

A session passes the watchdog validation when A1–A9 pass for every fitted
digit (A2 marking a digit unreachable is a recorded finding, not a failure —
but then the digit's duty protection is **not** validated and must not be
reported as such).

---

## 6. Observability gaps found while writing this (fix candidates, not done)

1. **The duty thresholds are invisible and untunable from the console.**
   `config` prints `current.*` mask/trip/clear but **not**
   `stallDutyThreshold`/`stallTimeThreshold`, and there are no `set` keys for
   them (only `current.trip`, `current.clear`, `current.trip_s`,
   `current.clear_s`). The bench cannot verify which threshold is in force or
   lower it to a reachable value without a firmware change. Candidate:
   `set current.duty` / `set current.duty_s` + print them in `config`.
2. **`stallCount` never reaches the wire.** It exists in telemetry
   (`motorStallCount[]`) but is emitted in neither the `T,` line nor `status`.
   Candidate: add it to `status`/telemetry.
3. **The latch clears on any config commit** (§1 table, P7) as a side effect
   of `configure()`. Console-only, so not a wearer-facing hole, but it should
   be a decision, not an accident.

## 7. Smooth recovery — recommendation only (no implementation without Matheus)

The latch is deliberate and correct for the no-current-sensing case: after the
pulse is cut, duty carries no load information, so any auto-clear would fire
instantly and the servo would re-stall in a cycle (chatter → heat). Options,
in order of preference:

1. **Console/display "resume after stall" with wearer consent (recommended).**
   A new command clears the per-digit latch **and** forces the hand back into
   the wearer-wait state (limp, SOS) until the 4 s press / display button —
   reusing the existing consent machinery instead of inventing a new one. The
   operator removes the obstruction first; the wearer's deliberate act is the
   confirmation. Strictly better than today's only option (full restart), and
   consistent with "nothing energises the hand but the wearer".
2. **Bounded auto-retry with cooldown.** After a thermal cooldown (say 5–10 s)
   re-arm the digit for at most N (say 2) re-trials; a second trip latches
   permanently. Recovers transient obstructions without human action, but
   re-energises a possibly still-obstructed servo — acceptable only with the
   retry bound, and it weakens the conservative posture deliberately chosen
   in 142c825.
3. **Current-based auto-clear** — not available: no current-sense hardware is
   populated, and this is exactly the gap the populated-ACS712 campaign
   (`verification/README.md` → direct motor-stall sensing) would close. Once
   current sensing exists, the current path's clear-on-low-current logic
   already provides smooth recovery, and the duty latch becomes moot for
   fitted channels.

Whatever is chosen, decide item §6.3 (config-commit side effect) at the same
time, so there is exactly one documented recovery semantics. **Nothing here
is implemented; this section is a suggestion for Matheus to approve or reject.**