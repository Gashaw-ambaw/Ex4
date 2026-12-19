# track1 and car: ruler measurements, 2026-12-19

All numbers MEASURED by B with a ruler on 2026-12-19 (cm), unless marked ESTIMATE. Marks 1-6, K1, K2 are in [track1_measure.png](img/track1_measure.png); the arc height in [track1_arc_height.png](img/track1_arc_height.png).

## Sheet and road (track1, drawn by hand, so not uniform)
| Item | cm |
|---|---|
| Sheet | 100 high x 70 wide |
| Road width 1 (top straight) | 14.2 |
| Road width 2 (right straight) | 13.5 |
| Road width 3 (bottom straight) | 14.0 |
| Road width 4 (left, upper) | 14.1 |
| Road width 5 (snake middle) | 16.1 |
| Road width 6 (left, lower) | 13.6 |
| Mean of 1-6 | 14.25 (range 13.5-16.1; without 5: 13.9) |
| K1 chord (bottom-left bend, dashed line) | 14.5 |
| K2 chord (snake bend, dashed line) | 15.5 |
| K1 sagitta (arc height over the chord) | 4.5 |
| K2 sagitta | 5.0 |
| Dashed-line radius K1 = C^2/(8S)+S/2 | 8.1 (ESTIMATE: circle through three points of a hand-drawn bend; sagitta +-0.5 cm gives about 7.3-8.9) |
| Dashed-line radius K2 | 8.5 (ESTIMATE, same) |

Car turn circle (A, MEASURED, `docs/pilot/controller_notes.md`): about 12 cm at throttle 0x9A/0x9B, 17-18 cm at 0x93.
The car cannot follow the dashed line in K1 and K2 (8 cm < 12 cm). It has to cut the inside of the bend. Best circle over the same
chord (ESTIMATE): R 12 cm cuts 2.2 cm (K2) / 1.9 cm (K1) inside the dashed line; R 17.5 cm cuts 3.2 cm (K2) / 2.9 cm (K1).
Half road width is about 6.8-8.0 cm, so it fits only if the entry is right: the margin is about 4-5 cm at R 17.5, minus detection, delay and entry errors.

## Car
| Item | cm | Code today |
|---|---|---|
| Wheelbase | 4.0 | `--car real` 4.0 (agrees); stock simulator 4.5; A's `ControllerConfig` default 6.0 |
| Camera height, bottom of the camera | 2.8 | - |
| Camera height, top of the camera (camera is 1 cm tall) | 3.8 | - |
| Camera height, middle | 3.3 | stock 3.3, `--car real` 3.4 (agree) |
| Camera forward of the rear axle | 3.5 | not checked in the code yet |
| Car width | 3.0 | not checked in the code yet |

## Status
- Sheet 100 x 70, road width (mean 14.2) and the car numbers are in `track.json` and [car_day](car_day.md) rows 7-8.
- Wheelbase and camera height in the simulator already match `--car real`.
- Still open: the real bend radius (K1, K2), the top-left corner of the sheet, and the turn circle at throttle 0x93 vs 0x9A.
