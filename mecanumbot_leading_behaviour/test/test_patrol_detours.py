#!/usr/bin/env python3
"""
Unit tests for the places the search patrol visits off the lead route.

The claim is the one asked for on 2026-11-26: a robot that has lost its human
also searches from behind the screens, which nobody walking the route can see
into, without leading anybody there. No ROS.
"""

import ast
import os

import pytest
import yaml

from mecanumbot_leading_behaviour.behaviours.patrol import (
    detour_from_literal,
    with_detours,
)

ROUTE = ["start", "cp1", "cp2", "cp3"]


def point(x, y):
    return (x, y)


def test_no_detours_is_the_route():
    assert with_detours(ROUTE, [], point) == ROUTE
    assert with_detours(ROUTE, None, point) == ROUTE


def test_a_detour_follows_its_checkpoint():
    patrol = with_detours(ROUTE, [{"after": 2, "x": 0.1, "y": 2.2}], point)
    assert patrol == ["start", "cp1", "cp2", (0.1, 2.2), "cp3"]


def test_the_route_itself_is_left_alone():
    route = list(ROUTE)
    with_detours(route, [{"after": 0, "x": 1.0, "y": 1.0}], point)
    assert route == ROUTE


def test_detours_after_one_checkpoint_keep_the_file_order():
    patrol = with_detours(
        ROUTE,
        [{"after": 1, "x": 1.0, "y": 0.0}, {"after": 1, "x": 2.0, "y": 0.0}],
        point,
    )
    assert patrol[2:4] == [(1.0, 0.0), (2.0, 0.0)]


def test_a_detour_after_the_last_route_checkpoint_ends_the_patrol():
    patrol = with_detours(ROUTE, [{"after": 3, "x": 5.0, "y": 5.0}], point)
    assert patrol[-1] == (5.0, 5.0)


@pytest.mark.parametrize("after", [-1, 4, 10])
def test_after_has_to_name_a_route_checkpoint(after):
    with pytest.raises(ValueError, match="route checkpoint"):
        detour_from_literal({"after": after, "x": 0.0, "y": 0.0}, len(ROUTE))


@pytest.mark.parametrize(
    "entry",
    [{"x": 0.0, "y": 0.0}, {"after": 1, "X": 0.0, "Y": 0.0}, "not a dict"],
)
def test_a_malformed_detour_says_what_a_detour_is(entry):
    with pytest.raises(ValueError, match="'after'"):
        detour_from_literal(entry, len(ROUTE))


def test_the_ethology_lab_searches_behind_the_west_screens():
    path = os.path.join(
        os.path.dirname(__file__), "..", "config", "Eto_behaviour_setting_constants.yaml"
    )
    with open(path) as stream:
        params = yaml.safe_load(stream)["bottom_up_tree_node"]["ros__parameters"]
    route = params["Dog_checkpoints"][:-1]
    detours = [ast.literal_eval(entry) for entry in params["patrol_detours"]]
    patrol = with_detours(route, detours, point)
    assert len(patrol) == len(route) + 1
    # between waypoints 9 and 10, the last stretch of the route (8 and 9
    # until waypoint 8 was added next to the north wall on 2026-12-09)
    assert patrol.index((0.10, 2.20)) == 10
