"""Tests for reach.py: can the measured car drive from a start gate to a goal box and stay inside the road?
The expected answers were MEASURED with the scratch script the module was made from (same search, same numbers)."""

from src.world.sim.reach import main, reachable

START = (9.9, 23.4, 102.6)  # track1: x cm, y cm, heading in degrees (0 = east, 90 = south); a pose the simulated car drove
PAST_U_TURN = (30, 45, 85, 99)  # track1 goal box after the S and the U-turn: x0, x1, y0, y1 in cm


def test_a_stretch_the_simulated_car_really_drove_is_reachable():
    assert reachable("track1", START, (31, 34, 59.5, 62.5), 113) is not None


def test_past_the_s_and_the_u_turn_more_than_3_cm_inside_the_road():
    # Free start gate (the default): start up to 8 cm left or right of START, heading up to 30 degrees off.
    assert reachable("track1", START, PAST_U_TURN, 0, clearance_cm=3.0) is not None


def test_from_the_cars_own_pose_at_16_4_s_the_u_turn_cannot_be_made():
    # road1, no start gate: the search starts from this one pose only.
    assert reachable("road1", (35.0, 68.0, 156.1), (25, 45, 88, 99), 0, gate_cm=0, gate_deg=0) is None


def test_a_car_that_turns_twice_as_wide_cannot_get_past_the_u_turn():
    assert reachable("track1", START, PAST_U_TURN, 0, turn_scale=0.5) is None


def test_the_command_line_prints_one_line_per_question(capsys):
    main(["track1", "9.9", "23.4", "102.6", "31", "34", "59.5", "62.5", "113"])
    main(["road1", "35", "68", "156.1", "25", "45", "88", "99", "0", "--gate", "0", "--gate-deg", "0"])
    # 38 cm: the path the scratch script found for the same question (MEASURED).
    assert capsys.readouterr().out.splitlines() == ["reachable, path 38 cm", "NOT reachable"]
