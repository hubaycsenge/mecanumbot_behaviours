"""What the LED condition's lights show while the robot leads."""

import math

import pytest

from mecanumbot_leading_behaviour.behaviours.led_signals import (
    BACK_CORNERS,
    FRONT_CORNERS,
    LEFT,
    PANEL_LEDS,
    direction_corners,
    RIGHT,
    STRAIGHT,
    facing_corners,
    lead_side,
    distance_along_route,
    progress_fill,
    route_fill,
    route_length,
)

BAND = math.radians(30.0)


# --- progress ----------------------------------------------------------------


def test_nothing_is_lit_before_the_robot_has_moved():
    assert progress_fill(8.0, 8.0) == 0


def test_the_bar_is_full_where_the_robot_parks_not_at_the_target_itself():
    assert progress_fill(8.5, 0.5, stop_distance=0.5) == PANEL_LEDS


@pytest.mark.parametrize('eighths', range(PANEL_LEDS + 1))
def test_one_led_per_eighth_of_the_way(eighths):
    distance = 8.0 - eighths
    assert progress_fill(8.0, distance) == eighths


def test_an_led_is_only_lit_once_its_eighth_is_driven():
    assert progress_fill(8.0, 7.01) == 0
    assert progress_fill(8.0, 6.99) == 1


def test_driving_away_from_the_target_shows_nothing_rather_than_less_than_nothing():
    assert progress_fill(8.0, 9.5) == 0


def test_overshooting_the_stop_distance_is_still_a_full_bar():
    assert progress_fill(8.0, 0.1, stop_distance=0.5) == PANEL_LEDS


def test_a_drive_that_starts_where_it_ends_counts_as_done():
    assert progress_fill(0.3, 0.3, stop_distance=0.5) == PANEL_LEDS


# --- direction ---------------------------------------------------------------


def test_a_destination_ahead_is_straight():
    assert lead_side(0.0, BAND) == STRAIGHT
    assert lead_side(math.radians(29.0), BAND) == STRAIGHT
    assert lead_side(math.radians(-29.0), BAND) == STRAIGHT


def test_a_positive_bearing_is_to_the_left():
    assert lead_side(math.radians(60.0), BAND) == LEFT
    assert lead_side(math.radians(-60.0), BAND) == RIGHT


def test_a_destination_behind_still_has_a_side():
    assert lead_side(math.radians(170.0), BAND) == LEFT
    assert lead_side(math.radians(-170.0), BAND) == RIGHT


def test_a_side_being_shown_is_held_inside_the_band():
    bearing = math.radians(25.0)
    assert lead_side(bearing, BAND, previous=STRAIGHT) == STRAIGHT
    assert lead_side(bearing, BAND, previous=LEFT) == LEFT


def test_a_held_side_is_let_go_near_straight_ahead():
    assert lead_side(math.radians(10.0), BAND, previous=LEFT) == STRAIGHT


def test_the_other_side_is_not_held():
    assert lead_side(math.radians(-25.0), BAND, previous=LEFT) == STRAIGHT


# --- addressing --------------------------------------------------------------


def test_a_person_in_front_is_shown_the_front_panels():
    assert facing_corners(0.0) == FRONT_CORNERS
    assert facing_corners(math.radians(80.0)) == FRONT_CORNERS
    assert facing_corners(math.radians(-80.0)) == FRONT_CORNERS


def test_a_person_behind_is_shown_the_back_panels():
    assert facing_corners(math.pi) == BACK_CORNERS
    assert facing_corners(math.radians(-100.0)) == BACK_CORNERS


# --- pointing at the target ----------------------------------------------------

SPREAD = math.radians(67.5)


@pytest.mark.parametrize(
    "bearing_deg, expected",
    [
        (0.0, ("fl", "fr")),
        (45.0, ("fl",)),
        (90.0, ("fl", "bl")),
        (135.0, ("bl",)),
        (180.0, ("bl", "br")),
        (-135.0, ("br",)),
        (-90.0, ("fr", "br")),
        (-45.0, ("fr",)),
    ],
)
def test_the_panels_on_the_targets_side_point_at_it(bearing_deg, expected):
    assert direction_corners(math.radians(bearing_deg), SPREAD) == expected


def test_a_target_behind_a_robot_facing_the_person_lights_the_back():
    assert direction_corners(math.radians(170.0), SPREAD) == BACK_CORNERS


def test_some_panel_always_points_at_the_target():
    for degrees in range(-180, 181):
        assert direction_corners(math.radians(degrees), SPREAD)


def test_a_target_on_the_edge_between_two_directions_does_not_flicker():
    just_past = math.radians(26.0)
    assert direction_corners(just_past, SPREAD) == ("fl",)
    assert direction_corners(just_past, SPREAD, previous=FRONT_CORNERS) == FRONT_CORNERS


# --- progress along the route (2026-12-02) -----------------------------------


class _P:
    def __init__(self, x, y):
        self.x, self.y = float(x), float(y)


# An L of three 4 m stretches that doubles back: 0 -> 1 -> 2 -> 3.
ROUTE = [_P(0, 0), _P(4, 0), _P(4, 4), _P(0, 4)]


def test_the_route_is_measured_along_its_stretches():
    assert route_length(ROUTE) == pytest.approx(12.0)


def test_the_bar_does_not_empty_at_a_checkpoint():
    # Reaching checkpoint 1 moves the route index on to 2; the fill must not
    # drop, which it did when every leg measured its own start.
    before = route_fill(ROUTE, 1, _P(3.9, 0.0))
    after = route_fill(ROUTE, 2, _P(4.0, 0.1))
    assert after >= before > 0


def test_the_bar_grows_along_the_whole_route():
    path = [(1, _P(1, 0)), (1, _P(3, 0)), (2, _P(4, 1)), (2, _P(4, 3)), (3, _P(3, 4)), (3, _P(1, 4))]
    fills = [route_fill(ROUTE, index, where) for index, where in path]
    assert fills == sorted(fills)
    assert fills[0] < fills[-1]


def test_a_route_that_doubles_back_is_read_by_the_stretch_being_driven():
    # (1, 4) on the last stretch is 3 m from (4, 0) on the first, but heading
    # for checkpoint 3 it is 11 m along the route.
    assert distance_along_route(ROUTE, 3, _P(1, 4)) == pytest.approx(11.0)


def test_the_bar_is_full_where_the_robot_parks_at_the_end_of_the_route():
    assert route_fill(ROUTE, 3, _P(0.5, 4), stop_distance=0.5) == PANEL_LEDS


def test_at_the_start_of_the_route_nothing_is_lit():
    assert route_fill(ROUTE, 0, _P(0, 0)) == 0
    assert route_fill(ROUTE, 1, _P(0, 0)) == 0
