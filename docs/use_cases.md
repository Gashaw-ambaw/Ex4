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
  5. Steps 2-4 repeat until the operator stops the race.
  6. System sends STOP and closes the files.
- **Alternative:** 5a. Error or Ctrl+C: the system sends STOP and closes the files (see [contract](../contract.md)).
- **Postcondition:** the original video, the overlay video and one CSV of the race exist.
- **Requirements:** FR-01 to FR-08, FR-11 to FR-13, NFR-01 to NFR-04.

## UC-2 Watch and stop from the phone
- **Actor:** operator
- **Precondition:** a race is running; the phone reaches the laptop (how: SRS Appendix B, item 2).
- **Main flow:**
  1. Operator opens the web page on the phone.
  2. System shows the live overlay with wheel % and speed %.
  3. Operator sets the maximum speed and presses Start.
  4. Operator presses Stop.
  5. System sends STOP.
- **Alternative:** 2a, 3a. Operator presses emergency stop: the system sends STOP at once.
- **Postcondition:** the car is stopped. The app never steered it (D5).
- **Requirements:** FR-16.

## UC-3 Run in the simulator
- **Actor:** developer
- **Precondition:** the simulator assets are built.
- **Main flow:**
  1. Developer starts a simulator run.
  2. System renders the camera view and gives it to the same control loop as UC-1.
  3. System sends each command to the simulated car and counts the loops.
  4. System shows the score when the run ends and saves a video (camera with overlay + map from above).
- **Alternative:** 3a. The car stays off the road too long: the run ends.
- **Postcondition:** a score for the run (loops, time off the road).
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
