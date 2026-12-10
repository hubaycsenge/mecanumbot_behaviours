"""The thank-you nod is played about wherever the body gaze left the head."""

import pytest

from mecanumbot_leading_behaviour.behaviours.gesture_offsets import (
    NECK_MAX_POS,
    NECK_MIN_POS,
    neck_about,
)

NOD = [6.0, 7.0, 6.0, 7.0, 6.0, 7.0]


def test_the_nod_starts_where_the_head_is():
    assert neck_about(6.8, NOD) == pytest.approx([6.8, 7.8, 6.8, 7.8, 6.8, 7.8])


def test_the_nod_keeps_its_shape_below_the_script():
    assert neck_about(5.2, NOD) == pytest.approx([5.2, 6.2, 5.2, 6.2, 5.2, 6.2])


def test_a_head_never_commanded_plays_the_script_as_written():
    assert neck_about(None, NOD) == NOD


def test_a_nod_near_the_top_is_clamped_to_the_neck():
    assert neck_about(8.2, NOD) == pytest.approx([8.2, NECK_MAX_POS] * 3)


def test_a_nod_near_the_bottom_is_clamped_to_the_neck():
    assert min(neck_about(1.0, [6.0, 5.0])) == NECK_MIN_POS


def test_an_empty_script_stays_empty():
    assert neck_about(6.0, []) == []
