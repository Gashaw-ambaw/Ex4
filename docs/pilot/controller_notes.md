# Controller notes (PILOT) — lane estimate → wheel % and speed %

Scope: the real `Pilot` of the contract (R2, R7, R14, R15): `LanePilot` = `LaneDetector` (see
[vision_notes.md](vision_notes.md)) + `LaneController`. Decisions used: D1 (follow the dashed middle
line), D7/D8 (newest frame, real time), D13 (lost line), D16 (0–100, 50 = straight), D17 (controller
structure), D18 (smoothing and safety), with Ron's choices of 2026-12-02: the car drives exactly ON
the dashed line; lost line → SEARCH towards the side where the line went → STOPPED; automatic
restart after a stable line. Status: tuned by hand on the lecturer's videos; automatic tuning in the
simulator (D3, D20) comes next.

Files: `src/pilot/controller.py` (`ControllerConfig`, `LaneController`), `src/pilot/lane_pilot.py`
(`LanePilot`, `LanePilotConfig`), `tests/pilot/test_controller.py`.
WORLD uses: `from src.pilot.lane_pilot import LanePilot` → `reset()`, `process(frame)`,
`set_max_speed(percent)` (web app cap, D5).

## Design (image space, no camera calibration)

1. **Target point** (pure-pursuit-like): walk along the yellow path from the car (bottom of the image)
   for `lookahead` × image height pixels (default 0.45). Walking along the path, not stopping at a fixed
   row, matters in sharp turns where the line runs almost horizontally.
2. **Steering** (D17): `steer = kp·e + kh·heading + kd·de/dt`, `wheel = 50 + 50·steer`.
   `e` = horizontal offset of the target point (−1 left edge … +1 right edge). The car drives exactly
   ON the dashed line (dashes under the centre of the car): `camera_center` = 0.5 (image centre) is
   the only knob, to correct a camera that is not mounted in the middle; there is no lane offset.
   `heading` = direction of the path at the target (−1 horizontal to the left, 0 straight up, +1 right).
   The heading term makes the wheel turn into a curve even when the target point is still near the
   centre (frame 8:270: e ≈ 0, heading −0.7 → wheel 32).
3. **Smoothing** (D18): clamp to `wheel_min..wheel_max`, deadband ±1, exponential smoothing
   (τ = 0.06 s), then a maximum change of **250 wheel points per second**. Everything uses the frame
   timestamps (`dt`), not the frame count, so the behaviour is the same at 10, 25 or 30 fps; `dt` is
   clipped to 0.2 s (no huge jump after a pause).
4. **Speed** (D17): `max_speed × (1 − 0.6·|wheel−50|/50 − 0.4·bend)` × confidence factor
   (0.6 … 1.0), clamped to `min_speed..max_speed` (20 %…60 % by default, never negative, R15).
   `bend` = angle between the start and the end of the path (90° = 1): the car slows down *before*
   the curve. Speeding up is limited to 60 %/s (gradual start, D18), slowing down to 250 %/s.
5. **Line lost / restart** (D13, state machine `FOLLOW → SEARCH → STOPPED → FOLLOW`):

   | State | Wheel | Speed | Leaves when |
   |---|---|---|---|
   | `FOLLOW` | steering above | speed above | line lost → `SEARCH` |
   | `SEARCH` | turned towards the side where the line went: `50 ± max(search_turn, abs(last wheel − 50) + search_push)` (30 → wheel 20 or 80), clamped, rate-limited | `search_speed` (20 %), never faster than before the loss | line back → `FOLLOW` (smooth: rate limits); still lost after `search_s` (1.0 s) → `STOPPED` |
   | `STOPPED` | aims at the line again if it is seen (car not moving) | 0 (automatic stop, no reverse) | line seen continuously for `resume_s` (0.5 s, time-based) → `FOLLOW` from `restart_speed` (15 %), then `accel` (60 %/s) |

   The side is the sign of the last steering (line going/curving left or right), updated only by a
   line seen for at least `search_reset_s` (0.2 s): one false detection just before a loss cannot flip
   the search side, and does not restart the 1 s search timer either. `latch_stop=True` (option, off
   by default) keeps the car stopped until `reset()`.

**Emergency stop = WORLD.** The pilot only makes *automatic* stops (line lost too long). The emergency
stop of the web app (D5, D18) is WORLD's job: when pressed, `run.py` / the car sink must send `STOP`
(speed 0) at once and keep sending it, ignoring the pilot, until the user presses Start; Start calls
`pilot.reset()` (wheel 50, speed ramps up from 0). The car adapter should also send speed 0 if no
command arrived for > 300 ms (watchdog) and on any exit (contract: `close()` sends `STOP`).

## Latency (video lag)

The command acts on an image that is already `latency_s` old (default 0.10 s = the D8 bound; set it to
the measured end-to-end value once WORLD measures it on the car / simulator). We compensate in two
simple ways:
- **look further ahead when going fast:** `lookahead + lookahead_latency_gain · latency_s · speed/100`
  (image heights): during the lag the car moves, so the point we aim at must be further along the line;
- **no aggressive gains:** smoothing τ is short (0.06 s) and `kd` small (0.02), because a large
  derivative on a delayed signal makes the car oscillate. If the sim shows oscillations with a larger
  latency, the tuning (D20) should lower `kp`/`kd` or raise `lookahead`, and lower `max_speed`.

## Numbers on the lecturer's videos (MacBook, 2026-12-02)

`python -m src.pilot.overlay_video` (LanePilot, default) vs. `--pilot placeholder`. "Wheel change"
= |wheel(n) − wheel(n−1)| between consecutive frames. ms = detection + control per 848×478 frame.

| Video | Frames | Placeholder: mean / max change, jumps > 20 | LanePilot: mean / max change, jumps > 20 | Mean speed % | Frames at speed 0 | ms mean / p95 |
|---|---|---|---|---|---|---|
| 4.mp4 | 818 | 3.62 / 92 / 34 | 2.13 / 21 / 1 | 38.7 | 23 (788–810, car held by hand) | 0.59 / 0.72 |
| 5.mp4 | 1501 | 4.04 / 100 / 48 | 2.60 / 22 / 2 | 34.6 | 0 | 0.58 / 0.73 |
| 6.mp4 | 595 | 6.09 / 100 / 39 | 2.84 / 20 / 0 | 35.2 | 0 | 0.58 / 0.67 |
| 7.mp4 | 899 | 2.62 / 89 / 26 | 1.48 / 22 / 2 | 39.8 | 0 | 0.58 / 0.68 |
| 8.mp4 | 1455 | 2.28 / 89 / 33 | 1.53 / 21 / 1 | 35.1 | 0 | 0.58 / 0.67 |

The remaining changes > 20 points all happen across a frame gap of 82–88 ms (variable frame timing,
R44): 250 points/s × 0.085 s ≈ 21, as designed. Video 4: the line is lost at 763 (car picked up), the
search ends 1 s later → STOPPED at 788, the line is stable again from 797 → restart at 811 (speed 15 %
then ramp). Video 5, 1071–1082 (car facing a cabinet after a hard left turn): SEARCH with the wheel
full left at 20 %, the line is found again at 1083 on the left, as expected. Fixtures: straight 7:60 →
wheel 55, speed 55; left curves 8:270 → 32 and 4:204 → 25; right curves 5:1023 → 79 and 6:222 → 66.

Sample frames (not committed, `outputs/` is ignored): `outputs/overlay/samples_controller/`
(magenta dot = target point; bottom-left debug line: frame, ms, confidence, state, e, heading, bend).

## Limits

- **Recorded videos are open loop:** the car in the video does not react to our commands, so these
  numbers only show that the commands are coherent and smooth, not that the car would stay on the
  track. Real validation (laps, departures, |offset|) needs the simulator (D19, D20) and the car.
- **D1 on the lecturer's videos:** the human driver stayed left of the dashed line, so on straights
  our wheel is a bit right of 50 (55–70): the controller wants to bring the car onto the line, as
  validated (drive ON the line).
- **Image-space gains** depend on the camera height/angle: values tuned on the lecturer's camera may
  not suit the simulator camera or our car; they must be re-tuned there (D20).
- **False detections** while the car is handled (hand in front of the camera) can briefly look like a
  line; the 0.2 s / 0.5 s time rules absorb them, a vision-side plausibility check (vision_notes
  "next steps" 4) would make this more robust.
- **Search on the real car:** turning hard at 20 % may be too fast or too slow for our car; `search_*`
  values must be checked in the simulator and on the car.

## Deviations from the PROPOSED decisions

- D13: replaced by Ron's validated policy (2026-12-02): SEARCH towards the line's side instead of
  "hold the last wheel", automatic restart after 0.5 s of stable line instead of "Start again"
  (`latch_stop=True` remains available). The latched emergency stop is WORLD's (see above).
- D18: the rate limit is per second (250 points/s ≈ 10 per frame at 25 fps), not "15 per frame", so
  that it does not depend on the frame rate. The E-stop latch and the 300 ms watchdog belong to WORLD.
- D17: the target point is taken along the path length instead of at a fixed image row; the speed
  formula also uses the path bend and the detection confidence.
- Parameters are a Python dataclass for now; `config/pilot.toml` (D11/D17) waits for the config
  format decision.
