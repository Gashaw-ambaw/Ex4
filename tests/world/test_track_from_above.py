"""Tests for track_from_above: register a hand-held overhead frame to the track1 mat picture, then find the car."""

from pathlib import Path

import cv2
import numpy as np
import pytest

from src.world import track_from_above as tfa

DATA = Path(__file__).parent / "data"
MAT_PX = (350, 500)  # width, height of the working mat picture: 0.2 cm per pixel
CM_PER_PX = 0.2
FRAME_W, FRAME_H = 270, 480  # the phone frame, shrunk to this size before registration

# Where the sheet corners (tl, tr, br, bl) land in the synthetic frame. All inside the frame, with perspective.
QUAD = np.float32([[40, 60], [235, 45], [250, 430], [25, 445]])
MAT_CORNERS = np.float32([[0, 0], [MAT_PX[0], 0], [MAT_PX[0], MAT_PX[1]], [0, MAT_PX[1]]])


def mat_gray():
    return cv2.resize(cv2.imread(str(tfa.MAT_PATH), cv2.IMREAD_GRAYSCALE), MAT_PX, interpolation=cv2.INTER_AREA)


def synthetic_frame(quad, rotated=False):
    """The mat picture seen by a phone: a bright sheet in perspective on a darker grey floor. Returns (gray frame, true mat->frame matrix)."""
    corners = np.roll(MAT_CORNERS, 2, axis=0) if rotated else MAT_CORNERS  # rolling by 2 = the sheet turned by 180 degrees
    h_true = cv2.getPerspectiveTransform(corners, np.float32(quad))
    floor = np.full((FRAME_H, FRAME_W), 90, np.uint8)
    sheet = cv2.warpPerspective(mat_gray(), h_true, (FRAME_W, FRAME_H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT, dst=floor)
    return sheet, h_true


def mapped_error_cm(h_found, h_true):
    """Take mat points through the true matrix, bring them back through the found one: how far off are they, in cm on the sheet."""
    pts = np.float32([[[80, 90]], [[260, 120]], [[170, 250]], [[90, 400]], [[280, 420]]])
    in_frame = cv2.perspectiveTransform(pts, h_true)
    back = cv2.perspectiveTransform(in_frame, np.linalg.inv(h_found))
    return float(np.linalg.norm(back - pts, axis=2).max()) * CM_PER_PX


def test_register_synthetic_upright():
    frame, h_true = synthetic_frame(QUAD)
    h, score = tfa.register(frame, None)
    assert h is not None and score > 0.6
    assert mapped_error_cm(h, h_true) < 0.5


def test_register_synthetic_rotated_180():
    frame, h_true = synthetic_frame(QUAD, rotated=True)
    h, score = tfa.register(frame, None)
    assert h is not None and score > 0.6
    assert mapped_error_cm(h, h_true) < 0.5  # the tool must pick the right turn by itself


def test_register_follows_a_sheet_that_creeps_out_of_the_frame():
    # Hand shake between frames is a few px. Here the sheet slides 6 px right and 1 px down per frame, for 10 frames: at the end about a third of
    # it is outside the frame. The black outside must not count as "dark line" (without the valid-pixel mask the error grew to 5.8 cm and then None).
    near_edge = QUAD + np.float32([20, 0])
    good, _ = synthetic_frame(near_edge)
    prev, _ = tfa.register(good, None)
    for k in range(1, 11):
        frame, h_true = synthetic_frame(near_edge + np.float32([6 * k, 1 * k]))
        h, score = tfa.register(frame, prev)
        assert h is not None and score > 0.6, f"lost the sheet at step {k}"
        assert mapped_error_cm(h, h_true) < 1.0, f"drifted at step {k}"
        prev = h


def test_register_uses_previous_matrix_when_no_sheet_corners_are_found(monkeypatch):
    # Forces the case the cut sheet makes on real frames: no usable corners. Only the previous matrix can save the frame.
    frame, h_true = synthetic_frame(QUAD)
    prev, _ = tfa.register(frame, None)
    monkeypatch.setattr(tfa, "sheet_quad", lambda gray: None)
    assert tfa.register(frame, None)[0] is None
    h, score = tfa.register(frame, prev)
    assert h is not None and score > 0.6
    assert mapped_error_cm(h, h_true) < 0.5


def test_register_gives_none_without_sheet():
    floor = np.random.default_rng(3).integers(60, 120, (FRAME_H, FRAME_W)).astype(np.uint8)  # a textured floor, not a flat one
    h, score = tfa.register(floor, None)
    assert h is None


@pytest.mark.parametrize("name", ["above_f024.jpg", "above_f240.jpg", "above_f456.jpg"])
def test_register_real_frame(name):
    # Real frames of the phone video of run e0_run3 (2026-12-19), shrunk to 270 x 480. The video is turned 180 degrees.
    gray = cv2.imread(str(DATA / name), cv2.IMREAD_GRAYSCALE)
    assert gray.shape == (FRAME_H, FRAME_W)
    h, score = tfa.register(gray, None)
    assert h is not None and score > 0.6  # spike on the same video: mean 0.83, min 0.75 (ESTIMATE threshold 0.6)


def test_warp_to_mat_has_mat_size():
    frame, h_true = synthetic_frame(QUAD)
    out = tfa.warp_to_mat(frame, h_true)
    assert out.shape == (MAT_PX[1], MAT_PX[0])


# ---- Task 2: find the car in the straightened picture ----

def mat_bgr():
    return cv2.resize(cv2.imread(str(tfa.MAT_PATH)), MAT_PX, interpolation=cv2.INTER_AREA)


def draw_car(img, x_cm, y_cm, angle_deg, colour):
    """A car-sized rectangle (3 x 7 cm, ESTIMATE of the visible body) with its long side along angle_deg (from +x towards +y)."""
    rect = ((x_cm / CM_PER_PX, y_cm / CM_PER_PX), (7 / CM_PER_PX, 3 / CM_PER_PX), angle_deg)
    cv2.fillConvexPoly(img, cv2.boxPoints(rect).astype(np.int32), colour)
    return img


def axis_error_deg(found_rad, expected_deg):
    d = abs(np.degrees(found_rad) - expected_deg) % 180  # an axis has no front: 0 and 180 are the same
    return min(d, 180 - d)


@pytest.mark.parametrize("colour", [(30, 140, 240), (25, 25, 25)], ids=["orange", "dark"])
def test_find_car_synthetic(colour):
    img = draw_car(mat_bgr(), 35.0, 50.0, 30, colour)
    found = tfa.find_car(img)
    assert found is not None
    x, y, axis = found
    assert abs(x - 35.0) < 1.0 and abs(y - 50.0) < 1.0
    assert axis_error_deg(axis, 30) < 10


def test_find_car_none_on_empty_mat():
    # The mat has thick road edges and dashes: none of them may be taken for the car.
    assert tfa.find_car(mat_bgr()) is None


@pytest.mark.parametrize("name,expected", [("above_f024.jpg", (62.0, 57.6)), ("above_f240.jpg", (59.6, 31.2))])
def test_find_car_real_frame(name, expected):
    # Expected places were read by eye on the straightened picture (+-1.5 cm). f024: yellow car on the dashed line; f240: dark car with a blue glow.
    bgr = cv2.imread(str(DATA / name))
    h, _ = tfa.register(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), None)
    found = tfa.find_car(tfa.warp_to_mat(bgr, h))
    assert found is not None
    assert abs(found[0] - expected[0]) < 2.0 and abs(found[1] - expected[1]) < 2.0


def test_find_car_none_when_car_left_the_sheet():
    # Frame 456 of the run: the car has already driven off the sheet.
    bgr = cv2.imread(str(DATA / "above_f456.jpg"))
    h, _ = tfa.register(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), None)
    assert tfa.find_car(tfa.warp_to_mat(bgr, h)) is None


# ---- speed: a good previous matrix is tried first ----

def test_register_tries_only_the_previous_matrix_when_it_is_good(monkeypatch):
    frame, _ = synthetic_frame(QUAD)
    prev, _ = tfa.register(frame, None)
    calls = []
    real_refine = tfa.refine
    monkeypatch.setattr(tfa, "refine", lambda gray, guess: calls.append(1) or real_refine(gray, guess))
    h, score = tfa.register(frame, prev)
    assert h is not None and len(calls) == 1  # the 2 sheet-corner guesses were not needed (they cost about 2/3 of the time)


# ---- Task 3: whole video -> rows -> CSV ----

import csv

FPS = 30


def colour_frame(quad, car_cm, angle_deg=90):
    """One synthetic phone frame in colour: the mat with a car at car_cm (or no car), seen through the quad on a grey floor."""
    mat = mat_bgr()
    if car_cm is not None:
        draw_car(mat, car_cm[0], car_cm[1], angle_deg, (25, 25, 25))
    h = cv2.getPerspectiveTransform(MAT_CORNERS, np.float32(quad))
    frame = np.full((FRAME_H, FRAME_W, 3), 90, np.uint8)
    cv2.warpPerspective(mat, h, (FRAME_W, FRAME_H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT, dst=frame)
    return frame


def write_video(path, car_positions, seed=1):
    """A hand-held video: the sheet shakes by up to 4 px. car_positions: one (x_cm, y_cm) or None per frame. Returns the truth list."""
    rng = np.random.default_rng(seed)
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), FPS, (FRAME_W, FRAME_H))
    for pos in car_positions:
        shake = rng.uniform(-4, 4, size=2).astype(np.float32)
        out.write(colour_frame(QUAD + shake, pos))
    out.release()
    return car_positions


def drive_up(n_still, n_move):
    """The car stands still n_still frames at (35, 80), then drives up the sheet (-y) at 20 cm/s."""
    return [(35.0, 80.0)] * n_still + [(35.0, 80.0 - 20.0 / FPS * (i + 1)) for i in range(n_move)]


def test_track_video_follows_known_path(tmp_path):
    truth = write_video(tmp_path / "v.avi", drive_up(0, 45))
    rows = tfa.track_video(tmp_path / "v.avi")
    assert len(rows) == 45
    found = [(r, p) for r, p in zip(rows, truth) if r.found]
    assert len(found) >= 0.95 * len(rows)
    assert all(abs(r.x_cm - p[0]) < 1.0 and abs(r.y_cm - p[1]) < 1.0 for r, p in found)
    assert rows[10].time_s == pytest.approx(10 / FPS) and rows[10].frame == 10


def test_heading_from_motion_picks_the_front(tmp_path):
    write_video(tmp_path / "v.avi", drive_up(0, 45))
    rows = [r for r in tfa.track_video(tmp_path / "v.avi") if r.found]
    # Driving up the sheet = towards -y = -90 degrees. The blob axis alone cannot tell front from back.
    assert all(abs(np.degrees(r.heading_rad) + 90) < 15 for r in rows[5:-5])


def test_heading_is_kept_while_the_car_stands_still(tmp_path):
    write_video(tmp_path / "v.avi", drive_up(15, 30) + [(35.0, 80.0 - 20.0)] * 15)  # stands, drives, stands again
    rows = [r for r in tfa.track_video(tmp_path / "v.avi") if r.found]
    assert all(abs(np.degrees(r.heading_rad) + 90) < 15 for r in rows)  # the first 15 frames too (filled from the first motion)


def test_found_is_zero_when_there_is_no_car(tmp_path):
    write_video(tmp_path / "v.avi", [None] * 5 + drive_up(0, 20)[:10] + [None] * 5)
    rows = tfa.track_video(tmp_path / "v.avi")
    assert [r.found for r in rows[:5]] == [False] * 5 and rows[0].x_cm is None
    assert all(r.found for r in rows[6:14])


def test_missing_video_raises_a_clear_error(tmp_path):
    with pytest.raises(tfa.VideoError, match="cannot open"):
        tfa.track_video(tmp_path / "nope.mp4")


def test_write_csv_header_and_empty_cells(tmp_path):
    rows = [tfa.Row(0.0, 0, 1.25, 2.5, -1.5, True), tfa.Row(0.033, 1, None, None, None, False)]
    tfa.write_csv(rows, tmp_path / "out.csv")
    lines = list(csv.reader(open(tmp_path / "out.csv")))
    assert lines[0] == ["time_s", "frame", "x_cm", "y_cm", "heading_rad", "found"]
    assert lines[1] == ["0.000", "0", "1.25", "2.50", "-1.500", "1"]
    assert lines[2] == ["0.033", "1", "", "", "", "0"]


# ---- Task 4: command line and debug picture ----

def test_main_writes_csv_and_debug_picture(tmp_path):
    write_video(tmp_path / "v.avi", drive_up(0, 12))
    out, debug = tmp_path / "path.csv", tmp_path / "path.png"
    assert tfa.main([str(tmp_path / "v.avi"), "--out", str(out), "--debug", str(debug), "--step", "1"]) == 0
    assert len(list(csv.reader(open(out)))) == 13  # header + 12 frames
    picture = cv2.imread(str(debug))
    assert picture.shape[:2] == (1000, 700)  # drawn on the full-size mat picture


def test_main_missing_video_returns_1(tmp_path, capsys):
    assert tfa.main([str(tmp_path / "nope.mp4")]) == 1
    assert "cannot open" in capsys.readouterr().err


def test_default_csv_name_is_next_to_the_race_files():
    assert tfa.default_csv(Path("outputs/races/e0_run3_2026-12-19.mp4")) == Path("outputs/races/e0_run3_2026-12-19_above.csv")


# ---- from the code review ----

def test_headings_driving_left_wraps_around_pi():
    # Heading is about 180 degrees (towards -x). The axis is given both ways round (0.05 and 3.1): both must give the front at about +-pi.
    found = [(50.0 - i, 20.0, 0.05 if i % 2 else 3.1) for i in range(20)]
    for angle in tfa.headings(found, fps=30):
        assert abs(abs(angle) - np.pi) < 0.2


def test_headings_still_frames_take_the_nearest_known_heading():
    # Still 4 frames, drive up 10 frames, still 4 frames. The axis of the still frames points the wrong way (down): the heading must stay "up".
    still_start = [(35.0, 80.0, np.pi / 2)] * 4
    moving = [(35.0, 80.0 - 1.0 * (i + 1), np.pi / 2) for i in range(10)]
    still_end = [(35.0, 70.0, np.pi / 2)] * 4
    angles = tfa.headings(still_start + moving + still_end, fps=30)
    assert all(abs(a + np.pi / 2) < 0.2 for a in angles)


def test_headings_none_where_the_car_was_not_found():
    assert tfa.headings([None, (35.0, 80.0, 1.0), None], fps=30)[0] is None


def test_headings_car_that_never_moves_keeps_its_axis():
    assert tfa.headings([(35.0, 80.0, 1.2)] * 5, fps=30) == [1.2] * 5


def test_step_below_one_is_refused(tmp_path):
    with pytest.raises(SystemExit):
        tfa.main([str(tmp_path / "v.avi"), "--step", "0"])


def test_video_is_released_when_the_frame_rate_is_unusable(monkeypatch, tmp_path):
    released = []

    class FakeCapture:
        def __init__(self, path): pass
        def isOpened(self): return True
        def get(self, prop): return 0.0
        def release(self): released.append(1)

    monkeypatch.setattr(tfa.cv2, "VideoCapture", FakeCapture)
    with pytest.raises(tfa.VideoError):
        tfa.track_video(tmp_path / "v.avi")
    assert released == [1]
