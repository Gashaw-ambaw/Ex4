# Vision notes (PILOT) — dashed middle line + overlay, first prototype

> Work log of the **older pilot** (`LanePilot`, `--pilot default` / `real`): how its line detector works and where its numbers come from.
> The default pilot is `trial` since 2026-12-28: see [SDD](../sdd.md) and [benchmark](../benchmark.md).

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
   Since 2026-12-17 the colour of the sheet itself is not "coloured" (see "Coloured sheets").
   **Relative contrast (2026-12-08):** a blob's strongest black-hat/top-hat value must be >= 0.4 × the
   strongest blob of the frame (faint grey painted chevrons are dropped; relative, so it follows the light).
4. Chaining **on the floor** (2026-12-08, `ground_chaining`): each dash centre is projected onto the
   floor with the camera model of D37 (`ground.py`) and dashes further than 80 cm are ignored. Seeds =
   dash nearest to the previous line (tracking) + the 4 dashes nearest to the car. From a seed, jump to
   the next dash: 2.5–11 cm away (+0.1 cm per cm of distance), turn <= 60° (first jump without history
   <= 85° from straight ahead), cost = distance × (1 + 2 (1 − cos turn)); then grow backwards, each dash
   nearer to the car than the last. Chain score = min(dashes, 4) − 8 × (distance between the chain and the
   bottom / band height): a long chain far away no longer beats a short one at the car. The tracked chain
   is kept unless a fresh chain scores 2 more. `ground_chaining=False` gives back the image-space
   chaining (<= 95 px, turn <= 50°, gap growth <= 1.6x); with `min_peak_ratio=0` and `score_max_dashes=0`
   it is identical, frame by frame, to the earlier detector (checked on 4.mp4 and 6.mp4).
5. Fit x(s), y(s) quadratics in arc length (works for steep and almost horizontal lines), extend
   straight down to the bottom row (at most 3 dash gaps), 20 points, blend 50/50 with the previous
   path when it did not jump. `found` needs >= 2 chained dashes; confidence = dashes / 4 (max 1).

All numbers are fields of `LaneDetectorConfig` with comments (one place to tune, D3, R6).

Other files: `overlay.py` (yellow polyline, green text with black outline top-right, red "LINE LOST",
small status line), `video_source.py`
(`FrameSource` reading every frame of a file), `overlay_video.py` (script).

Run: `python -m src.pilot.overlay_video` (macOS and Windows) → `outputs/overlay/<name>_overlay.mp4`
and `<name>_frames.csv` (frame, time, line_found, confidence, wheel, speed, pilot_ms).

## Numbers (MacBook, Python 3, OpenCV 5.1, 2026-12-02)

"pilot ms" = detection + placeholder control (a proportional stand-in, removed 2026-12-28) for one 848x478 frame; overlay drawing is ~0.13 ms more.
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

## Floor chaining: tight corners, the S and the chevrons (K6 mat, D37) — 2026-12-08

Problem: with the Pure Pursuit controller following the TRUE line the car laps cleanly at 15–60 %, so
the remaining departures came from the detector. Measured by projecting the chained dashes onto the
mat with the simulator camera and matching them to the true dash positions:
- **Top of the middle S (50–52, 22–30 cm):** the dashes turn 90° left. In the image the turn is much
  sharper than 50° (perspective), so the chain stopped after 1–2 dashes; the "nearest dash wins" first
  jump then linked the near dash to a speck near the horizon, or a long chain on the road seen straight
  ahead across the kerb won on score. The car went straight on.
- **Bottom of the right U (88–97, 77–78 cm):** the turning dashes leave the field of view; the chain
  switched to the bottom straight seen beyond the kerb.
- With floor chaining alone, a new failure appeared: the grey painted chevrons around x = 100–110 cm
  break into dash-sized pieces 1–3 cm apart (true dashes: 4.8 ± 0.5 cm), which chained into a fake line.

Fix (all in `LaneDetectorConfig`, pipeline step 3–4 above): chain in floor cm (`ground_chaining`,
`ground_max_step_cm`, `ground_min_step_cm`, `ground_step_per_cm`, `ground_max_turn_deg`,
`ground_first_turn_deg`, `ground_max_range_cm`), seeds nearest to the car on the floor, turn cost also
on the first jump, backward growth must approach the car, relative contrast test (`min_peak_ratio`),
score cap (`score_max_dashes`). The camera values are those of D37; the controller is unchanged.
Tried and dropped: a "no zig-zag" limit on the change of turn (60°) blocked the entry into real 90°
corners (0° then ~60° per dash); the contrast test removes the chevrons anyway.

Closed loop, LanePilot in the simulator (wheelbase 4.5 cm), lap order following the dashed line, clean
lap = full lap, 0 departures, < 60 s:

| Speed % | Seeds 1–5 before | Seeds 1–5 after | Seeds 6–10 after |
|---|---|---|---|
| 15 | 3/5 | **5/5** (57 s) | 5/5 |
| 20 | 4/5 | **5/5** (43 s) | 5/5 |
| 25 | 1/5 | **5/5** (41.5 s) | 5/5 |
| 30 | 1/5 | **5/5** (39 s) | 5/5 |
| 35 | – | **5/5** (37 s) | 5/5 |
| 40 | – | **5/5** (34.5 s) | 5/5 |

Official bench (`python -m src.world.sim.bench`, its checkpoint order does not follow the dashed line):
10 / 15 / 25 %: 0 departures on all 15 runs, checkpoints median 6 / 7 / 7 of 16, no lap (order issue).

Open loop (570 poses along the true line: centre, ±3 cm, ±12°): found 99.6 % → 100 %; chained dashes
on another branch 1.2 % → 0.2 % of found frames; chains with a non-dash blob (mostly the last, far one)
16.2 % → 11.2 %. Time per 640x360 simulator frame 1.55 ms mean, 1.73 ms p95 (budget D8: 50 ms).

Lecturer's videos (`python -m src.pilot.overlay_video`): pilot ms 0.67–0.70 mean, max < 1.9.

| Video | Found before → after | Path jumps > 40 px between found frames, before → after |
|---|---|---|
| 4.mp4 | 97.7 → 94.7 % | 99 → 74 |
| 5.mp4 | 97.2 → 96.1 % | 198 → 177 |
| 6.mp4 | 99.5 → 99.8 % | 92 → 71 |
| 7.mp4 | 100 → 100 % | 49 → 22 |
| 8.mp4 | 100 → 100 % | 81 → 40 |

Every frame lost only by the new detector was checked by eye (4: 698–810, 5: 137–148, 775–785, 838–841,
1073, 1256–1260, 1423): car upside down or held in a hand, fingers in front of the lens, car facing the
track edge. The old detector reported a "line" there made of 2 blobs at the image edge; "lost" is the
right answer (prefer lost to a wrong line). On frames where both find a line but disagree, the floor
chaining fixes two known failures (6:222 far line instead of the near curve, 6:481 bent border) and
follows the near curve on 6:202, 6:420, 6:565, 7:493; on 6:242–252 and 7:550 it still prefers a long
straight far line while the near dashes leave the image on the right (the old one kept the near dash).

Remaining known simulator failure: at the bottom of the right U, when the line has left the field of
view, both detectors report far blobs of another road (nearest chained dash 23–31 cm away; on the
lecturer's videos it is < 20 cm in 99 % of found frames). It does not cause a departure in the bench
now; a "chain must start within N cm" rule is the next candidate if it does.

## The real car (our sheet track, 2026-12-09)

**Data.** 48 hand-labelled frames (dash centres) from the four races of 2026-12-09
(`outputs/races/2026-12-09_essai{1,3,4}_original.mp4`) and two car tests (`outputs/car_test/133008`,
`135105`): glare spots (lamp, window), the rug and objects next to the sheet, the solid border near the
car, oblique dashes after a loss. Plus 7 frames with no dash visible (must be lost). Scripts and labels
in `outputs/vision_real/` (not committed). 9 of them are frozen in `tests/pilot/fixtures/real_*.jpg`
(640x360, upper half blacked out; 3 are copies with the dashes painted out, as negatives).

**Why it failed.** (1) Glare spots made the old Otsu polarity vote say "light lines on a dark road":
every frame after that looked for the wrong lines. (2) The rug, the furniture and the border near the
car gave dark blobs of dash size in the image, and they were chained.

**New filters** (`LaneDetectorConfig`, all on by default, each one can be switched off with 0/False):

| Option | Default | What it does |
|---|---|---|
| `ratio_polarity`, `polarity_min_factor` | True, 2.4 | polarity from brightness ratios (1/50/99 percentiles); below a factor 2.4 no vote, keep the current polarity. Glare reaches ~2.2, the inverted test frame 2.6 |
| `min_dark_ratio` | 0.35 | a line pixel is darker than its local background by 35 % of that background (black-hat / closing), instead of one global Otsu threshold: works in glare and shadow |
| `track_brightness`, `track_percentile` | 0.6, 75 | "track" around a dash = local background >= 0.6 x the 75th percentile of the region (saturated glare left out); the rug and the floor are darker |
| `max_core_brightness` | 0.8 | the darkest pixel of a blob must be <= 0.8 x track brightness: pale blobs (glare edges, reflections) are dropped |
| `dash_max_length_cm`, `dash_max_width_cm` | 10, 3 | blob size measured on the floor with the camera model (PCA): a long piece of border is not a dash |
| `max_gap_darkness` | 0.2 | two blobs are not chained if the gap between them is dark all along: that is a solid line, not two dashes |
| `ground_max_start_cm` | 25 | a chain must start within 25 cm of the car |
| `ground_step_ratio` | 2.5 | a chain's first/last step longer than 2.5 x its median step is cut (a jump to a piece of border) |

**Before / after** (same frames, default camera D37):

| | before | after |
|---|---|---|
| real frames, each on its own (48) | 24 (50 %) | 48 (100 %) |
| real frames, in sequence (tracking) | 26 (54 %) | 48 (100 %) |
| frames without dashes correctly lost (7) | 4 | 5 (e4:1110 glare, e4:1250 border still give a short path) |
| found % on the whole race videos | 78–100 % (essai4 77.9 %) | 100 % on all six |
| lecturer videos 4–8, found % | 94.7 / 96.1 / 99.8 / 100 / 100 | 97.1 / 96.7 / 100 / 100 / 100 |
| ms per frame (essai4, 1280x720 input) | 7.6 | 4.8 (exact halving before the resize) |

Simulator: snake bench and the hand-drawn peanut stay as before (peanut seeds 1–8 at 25 %: 7/8 clean
before and after; the failing seed moved from 3 to 6: very wide near dashes, wider than the 25 px kernel,
are dropped by the ring test for a few frames).

**Camera pitch (applied for the car pilot, see D40).** The wall/floor horizon on the real videos is at
row ~382 of 720, which gives pitch -2.3 deg (the D37 model, -0.7 deg, puts it at 367; in `ground.py` a negative pitch
looks up). With -2.3 the two road edges become parallel and ~20 cm apart (18–24 cm measured on the
sheet); with -0.7 they are 17.6–19.3 cm and not parallel. The detector does not depend on it for the
numbers above. The value is measured indirectly, from the horizon row, so it depends on the assumed
field of view (98.2 deg). It is applied to the real car since the teammate's commit db97173
(`CAR_CAMERA_PITCH_DEG` in `src/world/car.py`, used by `run.py` `car_pilot()`); the simulator and the
lecturer's videos keep -0.7.

**Known real-car failures.** Glare spot right on the far edge of the sheet (e4:1110) and the solid
border near the car (e4:1250) when no dash is visible: a short path with confidence 0.5. Lecturer video
4 752–777 (car in the hand) and 5:144, 5:836, 5:1306–1310 (only far dashes) are now lost instead of
found. About 160 lecturer frames (~2 %) now give a path > 40 px away from the old one at 80 % height;
a visual check of 48 runs found both better and worse cases (wrong: 4:377, 5:125, 5:754, short
border pieces; better: 4:212, 4:297, 5:400, 5:606).

## Solid road edges (real-car profile, 2026-12-11)

**Problem** (races 10-17 on track1, our copy of the lecturer's sheet). Open-loop replay of the originals at camera
pitch −2.3° (scratch `outputs/vision_edges/`, not committed). There are three kinds of failure:
- **Far, thin edge lines broken into pieces** (blur, low contrast). The pieces are dash-sized and the gaps are only
  faintly dark, so they passed `max_gap_darkness` and were chained. Examples: essai11 25-27 s (frames 664-694) and
  41-42.5 s (1039-1090); essai9 and essai8 too.
- **The car is already outside the road.** The chain takes the dashes beyond the edge (essai11 9-11 s), or a pen mark
  plus a blob at the sheet border (essai10 from 7.4 s, essai11 6.3-6.7 s).
- **At the windows reported for essai15 (8-12 s) and essai17 (8.2-9.5 s) the yellow line IS on the dashes**, in the live
  overlay and in the replay. There the car leaves because it does not turn enough (full lock, speed 30 %): the road
  edge is the next thing in view, but the detector did not follow it.

**Detection** (`LaneDetectorConfig.edge_detection`, off by default, on in `REAL_CAR_DETECTOR`):
1. A second, looser line mask from the same black-hat: response > 12 and ≥ 0.15 × the local background (the dash
   mask uses 0.35). Only pixels whose local background is ≥ 0.7 × the track brightness count, so a far edge does
   not merge with the room beyond the sheet. The loose mask joins the pieces of a solid line; between two dashes
   there is white sheet, so dashes stay apart.
2. A component of it is a **solid line** if all of these hold:
   - it does not touch the top of the region (the room);
   - it is ≥ 15 cm long on the floor (camera model, main direction; dashes ≤ 10 cm; near the car only ~20-25 cm of an
     edge is in view);
   - its median local background is ≥ 0.8 × the track brightness;
   - its darkest 20 % of pixels are ≤ 0.6 × the track brightness (far lines are blurred, so not the median);
   - ≥ 90 % of a 3 px ring around it is light sheet (at the sheet border one side is the floor).
3. Its centre line (middle of each run of pixels per column or row, chained greedily from the bottom, sideways jumps
   cost 3×) is returned as polylines:
   - `LaneEstimate.edges`: image points, for drawing;
   - `LaneEstimate.edges_ground`: floor cm, for the controller.

   Both are also filled when the line is lost.

**Never a dash, and never across an edge:**
- a blob lying on a solid line is not a dash (`edge_reject_dashes`);
- a step between two dashes that passes over a solid line is not allowed (two different roads);
- a chain whose nearest dash is separated from the car by a solid line loses `edge_cross_penalty` (4) points of
  score. This is a penalty, not a ban: a car already outside the road still sees the dashes across the edge.

**Overlay.** `LanePilot.process` returns a `PilotOutputWithEdges` when edges are on. It is a `PilotOutput` (the
contract is unchanged) with an extra `edges` field. `draw_overlay` draws those edges in red, under the yellow line.
WORLD's `race.py` therefore draws them without any change.

**Replay** (`real_car_config`, dead zone 5, speed cap = the CSV's maximum; "edge-chain" = most of the chained dashes
lie on a loose-mask component > 18 cm, my own check, without the new filters; ESTIMATE):

| Race | Window | Followed in the window | Edge-chain, whole race, before → after | Found, whole race, before → after |
|---|---|---|---|---|
| essai10 | 7-9 s | car outside the road; pen mark + sheet border (both) | 0.7 → 1.3 % (2 → 4 frames) | 68.8 → 71.1 % |
| essai11 | 9-14 s | dashes across the edge (car outside the road), both | **10.2 → 3.5 %** (83 → 26 frames) | 51.2 → 46.3 % |
| essai15 | 8-12 s | dashes (both); 0 edge frames | 1.7 → 0.4 % (20 → 5) | 74.0 → 72.2 % |
| essai17 | 8.2-9.5 s | dashes (both); 0 edge frames | 0.4 → 0 % (1 → 0) | 57.6 → 57.1 % |

Other races (detector only, `outputs/vision_edges/compare.py`):
- edge-chain essai9 5.4 → 3.3 %, essai8 1.3 → 0.2 %;
- found % changes by at most −1.8 points;
- essai1-6 of 2026-12-09 do not change.

The lecturer's videos 4-8 lose at most 0.3 points of found %.

**The default detector is unchanged**: frame by frame identical to the committed one on 5.mp4, 8.mp4, essai11 and
essai17 (5,006 frames; `outputs/vision_edges/same.py`).

**Remaining failures:**
- the chains left in essai11 at 41-42 s: the car faces the far edge, and 2-3 blobs at the right image border are
  still chained;
- some thick near edges in shadow are missed (essai11 700);
- the sheet border is taken as an edge when the car is off the sheet (essai15 1100);
- a far edge merged with a far dash row is drawn as a zig-zag red line (cosmetic).

Tests: `tests/pilot/test_road_edges.py`. Synthetic floor images cover: edges on both sides with the dashes still
followed; edges off by default; edges reported when the line is lost; a broken solid line (chained before, rejected
now); dashes beyond an edge (followed before, not now); config validation; time.

## Coloured sheets (2026-12-17)

**Problem.** On the lecturer's pink sheet the line was almost always lost. The sheet itself has chroma 70-90, above
`colour_chroma` (60), so every dash had "coloured" neighbours and was rejected as a kerb block.

**Fix** (`sheet_colour`, on by default, no setting per track). A pixel is "coloured" only if its chroma is >= 60 AND
it is still >= 60 after removing the part that is a shade of the sheet (from grey up to 1.5 x the sheet colour, so
shadow, blur and light spots are allowed). Where the sheet colour comes from:
- no line found yet: the median of the track pixels just in front of the car (lowest 40 % of the region);
- then: the median around the chained dashes, learned slowly (10 % per found frame). A frame that shows mostly grey
  floor does not change it;
- line lost for more than 90 frames: both, and the next line found sets the colour again;
- a sheet with chroma < 25 counts as grey: the test is then exactly the old one.

**Why not just switch the colour test off?** On the pink runs it gives the same result. But on the K6 mat in the
simulator (default profile, speed 20 and 30 %, seeds 1-3) the old and the new test give 6/6 clean laps with the same
output in every frame, and without the test the car leaves the road in 2 of the 6 runs.

**Replay of the recorded runs** (real-car profile, open loop, CSV times):

| Run | Sheet | Line found, before -> after |
|---|---|---|
| 2026-12-17 lect2_ref2, t <= 5 s | pink | 4.1 -> 97.9 % (lost: the last 3 frames, no dash chain in view) |
| 2026-12-17 lect3_ref3, t <= 13 s | pink | 13.3 -> 100 % |
| 2026-12-14 lect1_essai2 / essai3, whole run | pink | 28 -> 74 % / 30 -> 80 % |
| 2026-12-17 lect1_ref1, t <= 4.2 s | white | 100 -> 100 %, 0 frames differ |
| 2026-12-14 lect1_voiture2_essai2, t <= 19.5 s | white | 100 -> 100 %, 0 frames differ |

0 frames also differ on the other white lab runs of 2026-12-14, the runs of 2026-12-09, essai23 and the lecturer's
videos 4-8. In the home runs of 2026-12-10 and 2026-12-11 (warm light, the white sheet has chroma 20-30) 403 of
13,060 frames differ (3 %), and in the 6 home runs checked frame by frame (essai8, 11, 12, 15, 16, 17) no found frame became lost. The frames
looked at are mostly better (dashes in bluish light are kept).

**Time** (1280x720, Mac, median per frame): pink 5.2-5.6 -> 7.5-8.3 ms, white 6.2-6.6 -> 6.5-7.2 ms.

**Remaining failures:**
- pink, on the road: the line is on the dashes in the contact sheets, no solid edge or floor joint is followed. When
  the nearest dash is left out of the chain, the near end of the line is extended from the far dashes and is up to
  ~25 px (of 424, by eye) beside that dash (lect2 f110, lect3 f150, f162, f174). Cause: that dash is taller than
  `dash_max_height` (45 px). Fixed the same day, see "Near dash" below;
- pink, car already off the sheet: one frame seen where the chain mixes dashes of two roads (lect2 f225);
- home runs: after more than 90 lost frames on the brown wooden floor, a floor joint can be chained (essai8
  f204-239). essai12 f353-359: a blurred road edge is followed;
- blue sheet: only tested on a synthetic image, there is no video of one yet. A kerb with the same hue as the sheet
  is not rejected.

Tests: `tests/pilot/test_sheet_colour.py` (pink, blue and white sheets, kerb rejected on each, shadow, car half off
the sheet, coloured floor, reset, config validation).

## Near dash (real-car profile, 2026-12-17)

**Problem.** The dash right in front of the car is taller than `dash_max_height` (45 px) on the pink sheet, so it was
dropped. The path was then fitted on the further dashes and extended to the bottom of the image in the wrong place,
mostly at bend entries. In a hairpin the same limits (`dash_max_width`, `dash_max_aspect`) removed the near dash lying
across the image: line lost, or the painted sign chained instead (rose_h1 at 10.07-10.10 s).

**Fix** (`near_dash_range_cm`, 0 = off by default, 12 cm in `REAL_CAR_DETECTOR`). A blob over the pixel limits is still
a dash if all of these hold:
- its nearest point is at most 12 cm from the camera;
- on the floor it is at most 7 cm long and 0.3-1.2 cm wide (measured near dashes: up to 5.9 cm long, 0.4-0.8 cm wide);
- it does not touch the left or right side of the image. This is the important one: a road edge leaving the view
  shrinks through every dash size, but it always touches the side;
- at least 90 % of the ring around it is track. All the other tests (colour, solid edge, contrast) still apply.

Second part: a fresh chain that holds the whole tracked chain plus a real dash nearer to the car replaces it. Before,
tracking could keep the line that starts at the second dash (lect3_ref3 at 6.0 s).

**Replay**, old -> new. Distance = from the near end of the true near dash to the yellow line, in px of 424. The true
dash is picked by an automatic floor-size rule and checked by eye on contact sheets only, not labelled by hand:

| Run | Found | Distance, 90th percentile | Frames over 15 px |
|---|---|---|---|
| 2026-12-17 lect2_ref2, t <= 5 s (pink) | 97.9 -> 97.9 % | 28.6 -> 9.1 | 35.7 -> 2.1 % |
| 2026-12-17 lect3_ref3, t <= 13 s (pink) | 100 -> 100 % | 20.0 -> 12.6 | 15.1 -> 1.2 % |
| 2026-12-17 rose_h1, t <= 11 s (pink) | 96.3 -> 97.6 % | 6.4 -> 6.4 | 0.4 -> 0 % |
| 2026-12-17 rose_a1, t <= 16 s (pink) | 93.1 -> 93.1 % | 25.4 -> 8.6 | 11.1 -> 0 % |
| 2026-12-14 lect1_voiture2_essai2, t <= 19.5 s (white) | 100 -> 100 % | 8.8 -> 8.6 | 1.4 -> 0 % |
| 2026-12-17 lect1_ref1, t <= 4.2 s (white) | 100 -> 100 % | 5.5 -> 5.8 | 0 -> 0 % |

In the 22 other runs replayed (12 lab runs of 2026-12-14, 10 home runs) the share over 15 px never goes up and the
found share never goes down. One found frame became lost, in essai21b.

**Default stays off.** The simulator gains almost nothing, and with the rule off 600 of 600 frames checked are
identical to the old detector.

**Remaining failures:**
- car picked up or off the sheet: the sheet border or a blurred shadow can now pass as a near dash and give a line
  where there was none (2026-12-14 essai6 f520, f524; essai11 f626, f640);
- essai21b f298: a piece of a blurred road edge is followed, the line was lost before;
- rose_h1 from 10.77 s and rose_a1 from 14.9 s stay lost: no two dashes are in view there.

Tests: `tests/pilot/test_near_dash.py`.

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

`test_lane_detector_real_car.py` (19 tests): the 6 real frames with dashes are followed (±20 px of the
hand labels at 640x360), the 3 frames without dashes are lost, glare does not flip the polarity (the old
vote does), the old settings (`BEFORE_REAL_CAR`, every new filter off) fail on the rug and find lines on
the no-dash frames, a pale glare strip is rejected, tracking across fixtures, config validation. The
older documenting tests use `BEFORE_REAL_CAR` so that they still show what they were written for.

`test_lane_detector_ground.py` (12 tests): two frozen simulator frames at the top of the S
(`sim_s_corner_a/b.png`, expected x from the true dashes; image-space chaining takes the other branch),
a frame with painted chevrons (`sim_chevrons.png`; without the contrast test the chevrons are chained),
a synthetic 6 cm radius corner drawn on the floor with the camera model, left and right (floor chaining
>= 7 dashes, image chaining <= 4), config validation. `test_lane_detector_kerbs.py` now also checks
that the floor chaining alone avoids the kerbs of `sim_kerb_bend_a/b`.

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
