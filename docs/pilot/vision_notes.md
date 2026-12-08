# Vision notes (PILOT) — dashed middle line + overlay, first prototype

Scope: prerequisite (a) (R12–R16, R28): find the dashed middle line in the FPV video (D1), draw it in
yellow (D2) with "Wheel: NN%" / "Speed: NN%" (SRS FR-08), in real time (D8: >= 20 fps, < 100 ms).
Status: prototype, 2026-12-02. The wheel value is a placeholder (proportional to the line offset);
the real controller is a later task.

## Data

Lecturer's videos `data/videos/4.mp4 … 8.mp4` (848x478, ~25 fps). The camera is very low: the track
fills only the lower ~50 % of the image; the upper part shows the room, people's legs and furniture.
White track, black solid borders, short black dashes in the middle. Hard parts: sharp turns (the
dashes run almost horizontally across the image), the car facing the track edge (no dash visible),
the car picked up by hand, camera shake / motion blur, other parts of the track visible further away.

## Approaches tried (on sample frames, `outputs/exploration/`, not committed)

| Approach | Result |
|---|---|
| Adaptive threshold (mean, block 31) on the lower band | Finds the lines but also the floor texture and the edge of the track paper: many false blobs. |
| **Morphological black-hat (25 px kernel at 424 px width) + Otsu, floor at 25** | Keeps only thin dark things (dashes, borders); the large dark floor disappears. Clean masks. **Chosen.** |
| Straight line fit (Hough / one line) | Rejected without coding: the line is often strongly curved (sharp turns). |

## Chosen pipeline (`src/pilot/lane_detector.py`)

1. Downscale to 424 px wide; keep the band from 45 % of the height to the bottom.
2. Polarity: `auto` splits the band just in front of the car into a dark and a light class
   (Otsu, relative, no fixed brightness); the larger class is the track. A switch needs 15 frames in a
   row (a frame looking at the floor does not flip it). Black-hat for dark lines, top-hat for light lines.
3. Connected components = dash candidates: area 5–1500 px, box <= 80x45 px, aspect <= 8 (borders are
   long), not touching the top of the band, and the ring around the blob must be >= 60 % track surface
   (removes clutter on the floor and at the paper edge). **Colour test (2026-12-08):** a pixel is
   "coloured" if max(B,G,R) − min(B,G,R) >= 60; a blob whose box + 6 px ring is more than 5 % coloured
   is a kerb block (white block of a red/white kerb, yellow block), not a dash. Dashes and the
   black/white track measure 0 %; the test changes nothing on grey tracks.
4. Chaining: seeds = dash nearest to the previous line (tracking) + 4 dashes near the bottom
   centre. From a seed, jump to the next dash ahead (<= 95 px, turn <= 50°, a gap may grow by at most
   1.6x going away from the car: perspective), and also grow backwards towards the car.
   Chain score = number of dashes − 8 × (distance between the chain and the bottom / band height):
   the line near the car matters more than another piece of track further away. The tracked chain is
   kept unless a fresh chain scores 2 more.
5. Fit x(s), y(s) quadratics in arc length (works for steep and almost horizontal lines), extend
   straight down to the bottom row (at most 3 dash gaps), 20 points, blend 50/50 with the previous
   path when it did not jump. `found` needs >= 2 chained dashes; confidence = dashes / 4 (max 1).

All numbers are fields of `LaneDetectorConfig` with comments (one place to tune, D3, R6).

Other files: `overlay.py` (yellow polyline, green text with black outline top-right, red "LINE LOST",
small status line), `placeholder_pilot.py` (`Pilot` of the contract; wheel = 50 + 50 × offset of the
line at 80 % of the height; speed 40 %, 20 % while lost, last wheel kept), `video_source.py`
(`FrameSource` reading every frame of a file), `overlay_video.py` (script).

Run: `python -m src.pilot.overlay_video` (macOS and Windows) → `outputs/overlay/<name>_overlay.mp4`
and `<name>_frames.csv` (frame, time, line_found, confidence, wheel, speed, pilot_ms).

## Numbers (MacBook, Python 3, OpenCV 5.1, 2026-12-02)

"pilot ms" = detection + placeholder control for one 848x478 frame; overlay drawing is ~0.13 ms more.
End-to-end (decode + pilot + overlay, no writing): ~1 250 frames/s on videos 5 and 8.

| Video | Frames | Line found | Pilot ms mean / p95 / max | Lost frames |
|---|---|---|---|---|
| 4.mp4 | 818 | 97.9 % | 0.62 / 0.78 / 1.92 | 763–797 (car picked up by hand) |
| 5.mp4 | 1501 | 97.2 % | 0.59 / 0.74 / 1.30 | 140–142, 428–434, 653–656, 780–784, 842, 1071–1082, 1257–1259, 1308–1309, 1424–1431 |
| 6.mp4 | 595 | 99.5 % | 0.58 / 0.70 / 1.76 | 347, 350, 421 |
| 7.mp4 | 899 | 100 % | 0.59 / 0.70 / 0.90 | – |
| 8.mp4 | 1455 | 100 % | 0.60 / 0.70 / 1.61 | – |

After the colour test (2026-12-08, `python -m src.pilot.overlay_video`): identical found % on 5, 6, 7, 8;
4.mp4 97.9 % → 97.7 % (frames 766 and 775, car held sideways in a hand); pilot ms mean 0.60–0.62,
max 1.56. The path at 80 % height differs by more than 40 px on 41 frames out of 5 268, all when the car is held in
a hand (4.mp4 712–767) or when the old path ended on a sandal / a person (8.mp4 715–763, 7.mp4 646);
the new path follows the dashes there.

D8 budget (50 ms per frame for 20 fps, < 100 ms latency): used at ~1–2 %. There is room for a
full-resolution mode or extra checks if needed.

Lost frames checked by eye (5:141, 5:432, 5:1076, 5:1259, 5:1428): the car faces the edge of the
track or the floor; no dashed line is visible, so "lost" is the right answer.

## Kerbs in the simulator (K6 mat, D37) — 2026-12-08

Problem: in the first bend the yellow line followed the red/white kerb, the car followed it and left
the road (D38) at checkpoint 2/16, all speeds and seeds. Measured cause: the white kerb blocks are
separate, dash-sized blobs (a bounded length, so a length rule cannot reject them); in grey they look
like dashes and the red blocks between them count as dark track, so they passed every filter. With
the very low camera (3.3 cm) the real dashes of a sharp left bend bend away by more than `max_turn_deg`
in the image, so the chain stopped after 1–2 dashes and a kerb chain (6–8 blobs) won on score. The
colour test above removes the kerb blocks before chaining.

How "on the kerb/edge" is measured (scratch script, not committed): each found path is mapped back
to the mat with the simulator camera; a frame counts as **edge** if the median distance from the path
(points up to 40 cm ahead) to the road edge (road mask) is < 4 cm; the dashes are ~7–8 cm from it.

| Simulator measure | Before | After |
|---|---|---|
| Open loop: car moved along the road centre, 640 poses × 5 (centre, ±3 cm, ±12°), edge share of found frames | 14.1 % (found 99.8 %) | **1.1 %** (found 99.4 %) |
| Closed loop, LanePilot, speeds 10/15/25 × seeds 1, 3, edge share before the first departure | 29–48 % | **5–8 %** |
| Bench (`python -m src.world.sim.bench`), checkpoints median 10 / 15 / 25 % | 2 / 2 / 2 | 2 / 2 / 4 (best run 11/16) |

The bench still fails: after the fix the path stays on the dashes until the car leaves the road
(speed 15, seed 1: frames 196–232 all "centre"); the car does not turn enough. Controller
observation (not changed here): with a low camera a line parallel to the car but on its left looks
tilted to the right in the image, so the image-space heading term cancels the offset term. With
`kh = 0` the same runs give 0 departures and 3 checkpoints (then the car stops, line lost).

Optional temporal check (`jump_confirm`, `jump_gate`, OFF by default): a path that jumps more than
40 px from the previous one must be seen 2 frames in a row, else the frame says "lost". Simulator
edge share 1.1 % → 0.7 %, but the lecturer's videos lose 2–6 % of their found frames (legitimate
switches between lines), so it stays off.

Remaining wrong frames in the simulator (~1 %): chains made only of far blobs near the horizon
(signs, far kerb whose red is too thin to see, painted chevrons) when the near dashes do not chain.

Time: 0.6 ms per real frame (unchanged); ~1.4 ms per 640x360 simulator frame, of which ~0.9 ms is the
non-integer resize 640 → 424 (INTER_AREA); the colour test itself costs < 0.05 ms.

## Known failures (frame numbers)

- **False positive when the car is handled:** 5:837 (a hand in front of the camera, conf 0.75),
  4:714 (car upside down). Not a driving situation, but the controller must not trust a single frame.
- **Wrong line kept by tracking:** 6:222 (follows dashes of another part of the track at the left
  instead of the near dashes curving right), 6:481 (follows a bent border near the car).
  Tracking prefers the previous line; it recovers after a few frames.
- **Only far dashes visible:** 7:604, 6:296 — the path is a short piece near the horizon; the wheel
  value from it is not reliable (low look-ahead row not reached).
- **Wheel jumps** (> 20 points between two found frames): 26–44 per video, mostly when the car
  turns sharply or is shaken; the real controller needs smoothing / rate limit (see [controller_notes.md](controller_notes.md)).
- The first frame of a run has no history: the seed heuristic can pick a wrong line on very sharp turns.

## Tests (`tests/pilot/`)

`test_lane_detector_kerbs.py` (9 tests): two frozen simulator frames in a bend with a red/white kerb
(`sim_kerb_bend_a/b.png`, hand-measured line position; without the colour test the kerb is taken),
a synthetic red/white kerb next to dashes, a kerb alone (must be lost), grey real frames unchanged by
the colour test, the optional jump check.


26 tests, ~0.1 s: synthetic tracks in both polarities (dark-on-light and light-on-dark), borders
without dashes (must be lost), blank images, scaling to full size, config validation, tracking +
reset; 6 frozen real frames (424x239, upper part blacked out for privacy) with hand-measured line
positions (±12 px), one real frame without dashes, the same real frame with inverted brightness
(assignment-style dark road), overlay drawing, placeholder pilot behaviour, a timing test (< 25 ms).

## Next steps

1. ~~Controller~~ done: `LanePilot` (`src/pilot/lane_pilot.py`) is now the default pilot of
   `overlay_video.py`, see [controller_notes.md](controller_notes.md).
2. Move `LaneDetectorConfig` values into the parameter file (SRS NFR-05) once the config format is validated.
3. Real-time playback of a file (frame dropping, D7) for the live prerequisite-(a) demo.
4. Reduce false positives: require the chain to be consistent over 2–3 frames before trusting a new
   line; reject chains whose dashes are not evenly spaced.
5. Try the detector on simulator frames (WORLD) and on a dark-road track when one is available.
