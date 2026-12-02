# Vision notes (PILOT) — dashed middle line + overlay, first prototype

Scope: prerequisite (a) (R12–R16, R28): find the dashed middle line in the FPV video (D1), draw it in
yellow (D2) with "Wheel: NN%" / "Speed: NN%" (D23 proposal), in real time (D8: >= 20 fps, < 100 ms).
Status: prototype, 2026-12-02. The wheel value is a placeholder (proportional to the line offset);
the real controller (D17) is a later task.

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

1. Downscale to 424 px wide; keep the band from 45 % of the height to the bottom (D13).
2. Polarity (D14): `auto` splits the band just in front of the car into a dark and a light class
   (Otsu, relative, no fixed brightness); the larger class is the track. A switch needs 15 frames in a
   row (a frame looking at the floor does not flip it). Black-hat for dark lines, top-hat for light lines.
3. Connected components = dash candidates: area 5–1500 px, box <= 80x45 px, aspect <= 8 (borders are
   long), not touching the top of the band, and the ring around the blob must be >= 60 % track surface
   (removes clutter on the floor and at the paper edge).
4. Chaining (D15): seeds = dash nearest to the previous line (tracking) + 4 dashes near the bottom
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

D8 budget (50 ms per frame for 20 fps, < 100 ms latency): used at ~1–2 %. There is room for a
full-resolution mode or extra checks if needed.

Lost frames checked by eye (5:141, 5:432, 5:1076, 5:1259, 5:1428): the car faces the edge of the
track or the floor; no dashed line is visible, so "lost" is the right answer.

## Known failures (frame numbers)

- **False positive when the car is handled:** 5:837 (a hand in front of the camera, conf 0.75),
  4:714 (car upside down). Not a driving situation, but the controller must not trust a single frame.
- **Wrong line kept by tracking:** 6:222 (follows dashes of another part of the track at the left
  instead of the near dashes curving right), 6:481 (follows a bent border near the car).
  Tracking prefers the previous line; it recovers after a few frames.
- **Only far dashes visible:** 7:604, 6:296 — the path is a short piece near the horizon; the wheel
  value from it is not reliable (low look-ahead row not reached).
- **Wheel jumps** (> 20 points between two found frames): 26–44 per video, mostly when the car
  turns sharply or is shaken; the real controller needs smoothing / rate limit (D18).
- The first frame of a run has no history: the seed heuristic can pick a wrong line on very sharp turns.

## Tests (`tests/pilot/`)

26 tests, ~0.1 s: synthetic tracks in both polarities (dark-on-light and light-on-dark), borders
without dashes (must be lost), blank images, scaling to full size, config validation, tracking +
reset; 6 frozen real frames (424x239, upper part blacked out for privacy) with hand-measured line
positions (±12 px), one real frame without dashes, the same real frame with inverted brightness
(assignment-style dark road), overlay drawing, placeholder pilot behaviour, a timing test (< 25 ms).

## Next steps

1. Controller (D17, expert-controle): use `LaneEstimate` (path + confidence), look-ahead row,
   rate limit, lost-line policy (D13). Expose `confidence` to the controller (it is not in the
   contract's `PilotOutput`; it stays inside PILOT).
2. Move `LaneDetectorConfig` values into a TOML file (D11) once the config format is validated.
3. Real-time playback of a file (frame dropping, D7/D21) for the live prerequisite-(a) demo.
4. Reduce false positives: require the chain to be consistent over 2–3 frames before trusting a new
   line; reject chains whose dashes are not evenly spaced.
5. Try the detector on simulator frames (WORLD) and on a dark-road track when one is available.
