# Conclusions

Short description of the results (assignment To Do 11). The numbers come from the [benchmark](benchmark.md), the
[decisions](decisions.md) and the race files in `outputs/races/`.

## What was asked, what we reached
The task: a small RC car drives by itself, using only its camera video. To pass: one full lap in under 60 seconds without
leaving the lane. The goal: as many laps as possible in one minute.

**On our own hand-drawn track, the car drove 3.69 to 4.55 laps in 60 seconds, with nobody steering.**
We have not run the final code on the lecturer's track, so we cannot claim a lap there.

## Results on the real car
2026-12-27, final driving code, 60 seconds per race, laps measured from a phone video taken from above:

| Race | Direction | Laps | Car centre left the road | Body over a border line |
|---|---|---|---|---|
| `look12_back2` | reverse | **4.55** | no | 2.8 % of the time |
| `look12_fwd4` | forward | **4.01** | no | 5.2 % of the time |
| `look12_fwd3` | reverse (the name is wrong) | **3.69** | no | no figure in the benchmark |

"Reverse" means the other way around the track; the car never drives backwards. The lecturer counts a
departure when half of the car is outside the road ([D38](decisions.md)); we check that with the car's centre. With a stricter rule, "no part of the car over the line", these races would not
all be clean.

Not every run was good. Seven runs were filmed from above that day. In two others the centre left the road for 0.5-0.6 s, and
in the last two the car was touched by hand, so we do not count them.

## What worked
- **One pilot for the simulator and the car.** We could test a change without the car.
- **Following the dashed middle line,** with a short memory for when the line is lost.
- **Looking further ahead** (12 cm instead of 9 cm; 8.4 instead of 6.3 cm in tight bends). Before, the car left the road at one
  U-turn in reverse. After, it passed that place 12 times out of 12. It was also slower there, so the fix is not fully proven.
- **A wider left steering range.** The left turning radius went from about 16.5 cm to about 13.8 cm.
- **A faster video stream.** With 2 decoder threads instead of 12, and other changes since, the delay from camera to motion
  went from 0.64 s to 0.21-0.23 s.
- **Recording every race.** We could replay a failure and look for its cause.

## What did not work, and why
- **The older pilot.** It drove clean laps in the simulator with the first car model (25 out of 25). On the real car it once
  drove 60 s, about 2 laps, on an earlier hand-drawn track. Faster runs left the road, and it finished no lap on our final track.
  It saw only 20-31 cm ahead and had less than 1 cm of margin before the exit (simulator).
- **Turning earlier into corners, or entering them wide.** In the simulator, earlier turning cut the bends of narrow roads, and
  wide entries gave no gain. We dropped both.
- **Trusting the first simulator.** Its car turned tighter and reacted faster than ours. A clean lap there said little about the
  real car, so we measured our car and built a second model.
- **Slow starts and stops.** Some hand-drawn dashes (3.4-3.8 cm) are longer than the detector's limit. A better value worked in
  a replay, but it is not in the code.

## How close is the simulator to the car?
Close enough to help, not enough to replace the car. We have no single number for it.

| | Simulator, model of our car | Real car |
|---|---|---|
| One lap | 13.8 s (`track1`), 15.2 s (`road1`) | 12.7-14.9 s (our copy of `road1`) |

- This needs `--delay-ms 200`. With the default of 400 ms, the simulated car leaves the road.
- With 8 random cars going forward on `track1`, only 3 drove a full lap and 5 left the road. So a small change in the car can still break a run.
- The simulator has no camera shake, no glare and no change of light.

## Limits
- The final code was tested on our own track only.
- On the lecturer's videos, the final pilot finds the line in 84.0 % of the frames; the older one in 96.9 %. On the worst video
  it is 35.9 %. We do not know why yet. This is the main risk on another track.
- The video stream stopped in 2 of 4 starts on 2026-12-26. The cause is unknown.
- The phone page was tried on a real phone with the simulator only, not with the car.
- The recorded demo (`videos/`, 2026-12-28, four laps in 50.7 s) was filmed at home on our own track, not in class.

## What we would do next
1. Run the final code on the lecturer's track and film it from above.
2. Find why the line is lost on the lecturer's videos, and fix it.
3. Put the better dash length in the code and test it on the car.
4. Try the phone page with the car.
5. Find why the video stream stops, and give the simulator's closeness a number.
