"""The thank-you nod is played about where the gaze left the head, never past the neck stop."""

import pytest

from mecanumbot_leading_behaviour.behaviours.gesture_offsets import (
    NECK_MAX_POS,
    NECK_MIN_POS,
    neck_about,
)

NOD = [6.0, 7.0, 6.0, 7.0, 6.0, 7.0]


def test_the_nod_starts_where_the_head_is():
    assert neck_about(6.0, NOD) == pytest.approx(NOD)
    assert neck_about(5.2, NOD) == pytest.approx([5.2, 6.2] * 3)


def test_a_head_never_commanded_plays_the_script_as_written():
    assert neck_about(None, NOD) == pytest.approx(NOD)


def test_a_nod_from_the_top_of_the_range_is_made_just_below_it():
    # 2026-12-10: the gaze left the head at 7.41 and the nod went to 8.41,
    # into the neck's stop; the AX-12A shut down and the head stayed dead.
    nod = neck_about(7.41, NOD)
    assert max(nod) == pytest.approx(NECK_MAX_POS)
    assert nod == pytest.approx([6.41, 7.41] * 3)


def test_a_nod_from_the_bottom_of_the_range_is_made_just_above_it():
    assert min(neck_about(4.0, NOD)) == pytest.approx(NECK_MIN_POS)
    assert neck_about(4.0, NOD) == pytest.approx([4.71, 5.71] * 3)


def test_the_range_comes_from_the_caller():
    assert max(neck_about(7.0, NOD, low=5.0, high=7.2)) == pytest.approx(7.2)


def test_a_script_taller_than_the_range_is_clamped():
    assert neck_about(6.0, [6.0, 10.0], low=5.0, high=7.0) == pytest.approx([5.0, 7.0])


def test_an_empty_script_stays_empty():
    assert neck_about(6.0, []) == []
