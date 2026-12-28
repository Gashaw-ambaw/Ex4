# Use cases

Purpose: how each user reaches their goal, step by step. What the system must do ("shall") is in the [SRS](srs.md); each use case lists the requirements it uses.

## Actors
- **Operator:** a non-CS student who starts and stops a run.
- **Developer:** builds, tunes and tests the system.
- **Course staff:** check the races and count the loops.

## UC-1 Run a race
- **Actor:** operator
- **Precondition:** the car is on the track and the laptop is on the car's WiFi.
- **Main flow:**
  1. Operator starts the race.
  2. System takes the newest frame from the car and gives it to the pilot.
  3. System computes wheel % and speed % and sends the command to the car.
  4. System draws the overlay, adds a row to the CSV and a frame to each video.
  5. Steps 2-4 repeat until the operator presses Ctrl+C once (D39). Loops count in the first 60 s.
  6. System sends STOP, closes the files and saves why the race ended.
- **Alternative:** 5a. 120 s are over (safety limit), an error happens, or no new frame comes for 1 s (D41): go to step 6 at once.
- **Postcondition:** the car has received STOP. The race folder has the original video, the overlay video, the CSV, the telemetry and the settings.
- **Requirements:** FR-01 to FR-08, FR-11 to FR-13, FR-17, FR-18, NFR-01 to NFR-04.

## UC-2 Start, watch and stop from the phone
Works in the simulator with `run.py dashboard --phone`; not tried on a real phone or on the car (2026-12-28).

- **Actor:** operator
- **Precondition:** the system is ready on the laptop and the car is stopped; the phone reaches the laptop (how: SRS Appendix B, item 2).
- **Main flow:**
  1. Operator opens the web page on the phone and types the code shown on the laptop.
  2. Operator sets the maximum speed and presses Start.
  3. System drives the car as in UC-1 and shows the live overlay with wheel % and speed %.
  4. Operator presses Stop.
  5. System sends STOP.
- **Alternative:** 3a. Operator presses Stop at any moment (it is also the emergency stop), or the phone that started the drive is lost: the system sends STOP at once.
- **Postcondition:** the car is stopped. The app never steered it (D5).
- **Requirements:** FR-16.

## UC-3 Run in the simulator
- **Actor:** developer
- **Precondition:** the simulator assets are built.
- **Main flow:**
  1. Developer starts a simulator run.
  2. System renders the camera view and gives it to the same pilot and contract as UC-1.
  3. System sends each command to the simulated car and checks if it is on the road.
  4. The run ends after one full lap, or after 60 s of simulated time.
  5. System shows the score and saves a video (camera with overlay + map from above).
- **Alternative:** 3a. The car stays off the road for 0.75 s: the run ends.
- **Postcondition:** a score for the run: full lap yes or no, lap time, number of departures, time off the road.
- **Requirements:** FR-10, FR-15, NFR-07.

## UC-4 Overlay on a recorded video
- **Actor:** developer
- **Precondition:** an FPV video file is on the laptop.
- **Main flow:**
  1. Developer starts the overlay on the video.
  2. System reads the frames and gives each to the pilot.
  3. System draws the yellow line, "Wheel: NN%" and "Speed: NN%" on the frame.
  4. System writes the overlay video.
- **Alternative:** 3a. No line is found: the frame is written without the yellow line.
- **Postcondition:** an overlay video of the same frames exists.
- **Requirements:** FR-01, FR-03 to FR-05, FR-07 to FR-09.

## UC-5 Test with the laptop dashboard
- **Actor:** developer
- **Precondition:** the simulator assets are built, or the laptop is on the car's WiFi. This is a testing tool, not a race.
- **Main flow:**
  1. Developer starts the dashboard; a web page opens on the laptop.
  2. System shows the camera view and what the pilot decides.
  3. Developer chooses automatic or manual driving and presses Start.
  4. Developer presses Stop.
  5. System sends STOP and saves the drive.
- **Alternative:** 3a. The page or the camera goes silent: the system stops the car.
- **Postcondition:** the car is stopped and the drive is recorded. Manual driving is never used in a race (FR-06).
- **Requirements:** FR-19.
