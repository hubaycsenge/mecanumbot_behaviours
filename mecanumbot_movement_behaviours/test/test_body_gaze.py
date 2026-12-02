#!/usr/bin/env python3
"""
Unit tests for the head following the body the LiDAR expects.

The claims are the ones asked for on 2026-10-02: a nearer LiDAR signal makes the
head look further up, a known seat makes it look lower instead, and the head is
not left chasing the range noise of whatever it is looking at. The scenes are
the ones in the bags of 2026-09-30. Pure Python.
"""

import math
import os

import pytest

from mecanumbot_movement_behaviours.body_gaze import (
    BEAN_BAG,
    BODY_PROFILES,
    CHAIR,
    STANDING,
    BodyGazeController,
    GazeSettings,
    GazeTarget,
    NeckModel,
    Seat,
    choose_tilt,
    gaze_targets,
    profiles_from_literals,
    seat_from_literal,
    tilt_interval,
    wedge_range,
)

NECK = NeckModel()
# The neck as it was mounted until at least 2026-09-30: lens level at ~584
# ticks. The bags of that day were recorded with it. By 2026-10-21 it was
# level at ~505 (a ball on the floor, measured), so the head had moved on its
# servo in between.
NECK_UNTIL_SEPTEMBER = NeckModel(pitch_at_level=math.radians(4.7))
SETTINGS = GazeSettings()
# The robot at the map origin, looking down +x.
ROBOT = (0.0, 0.0, 0.0)
# A seeking pose 19 degrees up -- what 6.5 was under the old calibration.
REST = round(NECK.pos(math.radians(19.2)), 2)

BEAN_BAG_SEAT = Seat(BEAN_BAG, 1.5, 0.0, 0.7)
CHAIR_SEAT = Seat(CHAIR, 3.9, 0.0, 0.6)


def standing_at(distance):
    low, high = BODY_PROFILES[STANDING]
    return GazeTarget(distance, low, high, "somebody")


def pos_for(candidates=(), people=(), seats=(), robot=ROBOT):
    controller = BodyGazeController(seats=seats)
    return controller.desired(robot, list(people), list(candidates))[0]


def in_frame(pos, distance, height):
    low, high = NECK.visible_band(pos, distance)
    return low <= height <= high


class TestNeckModel:
    def test_the_measured_calibration(self):
        # 2026-10-21: level at ~505 ticks, so 27.5 degrees up at 600, 0.29 a tick.
        assert math.degrees(NECK.pitch(6.0)) == pytest.approx(27.5)
        assert math.degrees(NECK.pitch(5.0)) == pytest.approx(-1.5, abs=0.1)
        assert NECK.pos(0.0) == pytest.approx(5.05, abs=0.01)

    def test_position_and_tilt_are_inverses(self):
        for pos in (5.5, 6.0, 6.84, 8.0):
            assert NECK.pos(NECK.pitch(pos)) == pytest.approx(pos)

    def test_the_servo_range_is_respected(self):
        assert NECK.pos(math.radians(120.0)) == NECK.max_pos
        assert NECK.pos(math.radians(-120.0)) == NECK.min_pos

    def test_what_the_trials_of_2026_09_30_saw(self):
        # Head at 6.5: a pair of jeans from 0.7 m, and at 1.43 m a frame whose
        # bottom edge is 0.33 m up -- so a face at 0.55 m is at the very bottom.
        # With the neck as it was mounted then; today's model does not
        # reproduce this, which is the evidence the head moved on its servo.
        low, high = NECK_UNTIL_SEPTEMBER.visible_band(6.5, 0.7)
        assert high < 0.7
        low, high = NECK_UNTIL_SEPTEMBER.visible_band(6.5, 1.43)
        assert low == pytest.approx(0.33, abs=0.03)


class TestCloserMeansHigher:
    def test_a_nearer_body_tilts_the_head_further_up(self):
        positions = [pos_for(candidates=[(d, 0.0)]) for d in (3.5, 2.0, 1.2, 0.7)]
        assert positions == sorted(positions)
        assert positions[-1] - positions[0] > 1.0

    def test_a_standing_head_and_hips_are_in_frame_at_every_range(self):
        # 2026-11-26, 149 s: a person at 1.5 m framed knees to shoulders, the
        # head cut off. The head of a 1.75 m body is kept, and the hips too.
        for distance in (0.6, 0.75, 1.0, 1.5, 2.0, 2.7, 3.0, 4.0):
            pos = pos_for(candidates=[(distance, 0.0)])
            low, high = NECK.visible_band(pos, distance)
            assert high > 1.75, distance
            assert low < 0.9, distance

    def test_a_close_person_is_not_looked_over(self):
        # The 2026-10-16 pilot looked at the ceiling over people; on the
        # corrected neck, keeping the head leaves little more than a hand's
        # breadth of wall above it.
        for distance in (0.7, 1.0, 1.5, 2.0):
            pos = pos_for(candidates=[(distance, 0.0)])
            low, high = NECK.visible_band(pos, distance)
            assert high < 2.15, distance

    def test_a_close_person_lifts_the_head_above_the_driving_level(self):
        # The look back has to be visible: at 1.5 m the head rose by 0.15
        # (4 deg) on the waist rule, less than a nod.
        assert pos_for(candidates=[(1.5, 0.0)]) > 5.71 + 0.5

    def test_a_whole_standing_body_is_in_frame_from_three_and_a_half_metres(self):
        pos = pos_for(candidates=[(3.5, 0.0)])
        low, high = NECK.visible_band(pos, 3.5)
        assert low < 0.2 and high > 1.75

    def test_the_seeking_pose_alone_misses_the_body_up_close(self):
        # Why one fixed pose was never going to do.
        assert not in_frame(REST, 0.7, 0.875)

    def test_a_body_too_tall_for_the_frame_keeps_its_head(self):
        # Somebody standing 0.8 m away: floor to head is more than the frame
        # holds, so there is no tilt that fits it, and the top is kept.
        target = standing_at(0.8)
        lowest, highest, ideal = tilt_interval(NECK, target, SETTINGS.frame_margin)
        assert lowest == highest == ideal
        top = math.atan2(1.75 - NECK.camera_height, 0.8 - NECK.camera_forward)
        assert ideal == pytest.approx(top - NECK.vfov / 2.0 + SETTINGS.frame_margin)

    def test_a_body_that_fits_is_looked_at_round_its_middle(self):
        low, high = BODY_PROFILES[BEAN_BAG]
        target = GazeTarget(3.0, low, high, "somebody")
        lowest, highest, ideal = tilt_interval(NECK, target, SETTINGS.frame_margin)
        assert lowest < ideal < highest
        middle = math.atan2(0.375 - NECK.camera_height, 3.0 - NECK.camera_forward)
        assert ideal == pytest.approx(middle)


class TestSeats:
    def test_somebody_on_the_bean_bag_is_looked_at_lower(self):
        # The 08:46 run: a LiDAR return 1.43 m away, where the bean bag is.
        standing = pos_for(candidates=[(1.43, 0.0)])
        seated = pos_for(candidates=[(1.43, 0.0)], seats=[BEAN_BAG_SEAT])
        assert seated < standing - 0.5
        assert in_frame(seated, 1.43, 0.55)  # the face
        assert in_frame(seated, 1.43, 0.40)  # the shoulders
        assert not in_frame(standing, 1.43, 0.40)

    def test_a_chair_is_between_the_two(self):
        seats = [Seat(CHAIR, 1.5, 0.0, 0.6)]
        standing = pos_for(candidates=[(1.5, 0.0)])
        bean_bag = pos_for(candidates=[(1.5, 0.0)], seats=[BEAN_BAG_SEAT])
        chair = pos_for(candidates=[(1.5, 0.0)], seats=seats)
        assert bean_bag < chair < standing

    def test_an_empty_seat_is_not_looked_at(self):
        # Until 2026-11-27 an empty seat in view was a target; the gaze now
        # frames only what the fusion, the LiDAR or the camera reports.
        assert pos_for(seats=[CHAIR_SEAT]) is None

    def test_a_seat_with_a_return_on_it_is_one_target_not_two(self):
        targets = gaze_targets(ROBOT, [], [(1.4, 0.1)], [BEAN_BAG_SEAT], BODY_PROFILES)
        assert len(targets) == 1
        assert "bean_bag" in targets[0].label

    def test_a_seat_can_carry_its_own_heights(self):
        low_stool = Seat(CHAIR, 1.5, 0.0, 0.6, low=0.2, high=0.9)
        on = [(1.5, 0.0)]
        assert pos_for(candidates=on, seats=[low_stool]) < pos_for(
            candidates=on, seats=[Seat(CHAIR, 1.5, 0.0, 0.6)]
        )

    def test_an_unknown_kind_is_treated_as_standing(self):
        assert pos_for(candidates=[(1.5, 0.0)], seats=[Seat("hammock", 1.5, 0.0)]) == pos_for(
            candidates=[(1.5, 0.0)]
        )


class TestWhatIsLookedAt:
    def test_nothing_in_view_is_nothing_to_look_at(self):
        assert pos_for() is None

    def test_out_of_the_picture_is_ignored(self):
        assert pos_for(candidates=[(0.0, 2.0)]) is None  # 90 degrees to the left
        assert pos_for(candidates=[(-2.0, 0.0)]) is None  # behind

    def test_just_outside_the_picture_is_already_attended_to(self):
        # 30 degrees off axis: outside the 25.5 degree half-view, inside the
        # margin, so the head is ready as a turn brings the body into shot.
        bearing = math.radians(30.0)
        assert pos_for(candidates=[(2 * math.cos(bearing), 2 * math.sin(bearing))])

    def test_too_far_and_too_near_are_ignored(self):
        assert pos_for(candidates=[(6.0, 0.0)]) is None
        assert pos_for(candidates=[(0.1, 0.0)]) is None

    def test_the_view_turns_with_the_robot(self):
        facing_left = (0.0, 0.0, math.pi / 2.0)
        assert pos_for(candidates=[(0.0, 2.0)], robot=facing_left) is not None

    def test_a_tracked_person_comes_before_a_nearer_candidate(self):
        # A table leg at 1 m must not take the head off the person at 3 m.
        both = pos_for(people=[(3.0, 0.0)], candidates=[(1.0, 0.3)])
        alone = pos_for(people=[(3.0, 0.0)])
        assert in_frame(both, 3.0, 1.70)
        assert both == pytest.approx(alone, abs=0.35)

    def test_only_the_participant_counts_among_the_tracked(self):
        # The first track is the participant; another tracked person is not a
        # target, however near.
        targets = gaze_targets(ROBOT, [(2.5, 0.3), (1.0, 0.0)], [], [], BODY_PROFILES)
        assert len(targets) == 1
        assert targets[0].distance == pytest.approx(math.hypot(2.5, 0.3))
        assert "tracked participant" in targets[0].label

    def test_the_participant_is_framed_at_any_bearing(self):
        # Behind the robot: the head is at their height before a turn brings
        # them into shot, and a candidate in view does not take it.
        (target,) = gaze_targets(ROBOT, [(-1.5, 0.1)], [(1.2, 0.2)], [], BODY_PROFILES)
        assert target.distance == pytest.approx(math.hypot(1.5, 0.1))
        assert "out of view" in target.label
        near = pos_for(people=[(-0.9, 0.2)])
        far = pos_for(people=[(-3.0, 0.2)])
        assert near > far

    def test_a_participant_out_of_range_leaves_it_to_the_candidates(self):
        assert pos_for(people=[(6.0, 0.0)], candidates=[(1.2, 0.0)]) == pos_for(
            candidates=[(1.2, 0.0)]
        )

    def test_candidates_out_of_view_are_ignored(self):
        assert gaze_targets(ROBOT, [], [(-1.0, 0.0)], [], BODY_PROFILES) == []

    def test_a_candidate_comes_before_a_camera_wedge(self):
        gaze = BodyGazeController()
        assert gaze.desired(ROBOT, [], [(1.0, 0.0)], wedges=[3.0])[0] == pos_for(
            candidates=[(1.0, 0.0)]
        )

    def test_with_nothing_else_the_camera_wedge_is_framed(self):
        # The camera saw somebody the fusion could not place: the LiDAR inside
        # its wedge says how far off, and a standing body there is framed.
        gaze = BodyGazeController()
        pos, why = gaze.desired(ROBOT, [], [], wedges=[2.0])
        assert pos == pos_for(candidates=[(2.0, 0.0)])
        assert "camera detection's wedge" in why

    def test_the_nearest_wedge_decides_and_out_of_range_ones_are_ignored(self):
        gaze = BodyGazeController()
        assert gaze.desired(ROBOT, [], [], wedges=[3.5, 1.0])[0] == pos_for(
            candidates=[(1.0, 0.0)]
        )
        assert gaze.desired(ROBOT, [], [], wedges=[6.0, 0.1])[0] is None

    def test_the_controller_passes_the_wedges_on(self):
        gaze = BodyGazeController()
        assert gaze.update(0.0, ROBOT, [], [], REST, REST, wedges=[0.8]) > REST

    def test_of_two_candidates_the_nearer_decides(self):
        near_only = pos_for(candidates=[(1.0, 0.0)])
        assert pos_for(candidates=[(3.5, 0.2), (1.0, 0.0)]) == near_only

    def test_two_far_bodies_are_both_in_frame(self):
        pos = pos_for(candidates=[(3.0, 0.0), (4.0, 0.2)])
        assert in_frame(pos, 3.0, 0.875)
        assert in_frame(pos, 4.0, 0.875)

    def test_a_second_body_that_fits_narrows_the_choice(self):
        low, high = BODY_PROFILES[BEAN_BAG]
        targets = [GazeTarget(3.0, low, high, "a"), GazeTarget(4.0, low, high, "b")]
        tilt = choose_tilt(NECK, targets, SETTINGS.frame_margin)
        for target in targets:
            lowest, highest, _ = tilt_interval(NECK, target, SETTINGS.frame_margin)
            assert lowest - 1e-9 <= tilt <= highest + 1e-9

    def test_the_gaze_stays_inside_its_own_limits(self):
        assert pos_for(candidates=[(0.35, 0.0)]) <= SETTINGS.max_pos
        far_low = pos_for(candidates=[(4.4, 0.0)], seats=[Seat(BEAN_BAG, 4.4, 0.0)])
        assert far_low >= SETTINGS.min_pos


class TestController:
    def test_a_target_moves_the_head(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(0.8, 0.0)], REST, REST)
        assert pos > REST + 0.5
        assert "candidate" in gaze.reason

    def test_range_noise_does_not_move_it(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(1.0, 0.0)], REST, REST)
        assert pos is not None
        assert gaze.update(1.0, ROBOT, [], [(1.05, 0.0)], REST, pos) is None

    def test_commands_are_spaced_out(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(3.0, 0.0)], REST, REST - 1.0)
        assert pos is not None
        assert gaze.update(0.1, ROBOT, [], [(0.7, 0.0)], REST, pos) is None
        assert gaze.update(0.6, ROBOT, [], [(0.7, 0.0)], REST, pos) > pos

    def test_a_dropped_scan_does_not_make_the_head_nod(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(0.8, 0.0)], REST, REST)
        assert gaze.update(0.5, ROBOT, [], [], REST, pos) is None

    def test_with_nothing_left_the_head_returns_to_the_seeking_pose(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(0.8, 0.0)], REST, REST)
        assert gaze.update(2.0, ROBOT, [], [], REST, pos) == REST
        assert "seeking pose" in gaze.reason

    def test_a_person_dropping_out_does_not_send_the_head_to_whoever_is_behind(self):
        # The LED-condition run of 2026-10-05: a person at 0.8 m, something at
        # 3.1 m behind them, and the near one missing for a second at a time.
        gaze = BodyGazeController()
        near, far = [(0.8, 0.0)], [(3.1, 0.0)]
        pos = gaze.update(0.0, ROBOT, near, far, REST, REST)
        assert pos > REST + 0.5
        assert gaze.update(1.0, ROBOT, [], far, REST, pos) is None
        assert gaze.update(1.8, ROBOT, [], far, REST, pos) is None
        assert gaze.update(2.2, ROBOT, near, far, REST, pos) is None

    def test_a_further_body_is_followed_once_the_near_one_has_really_gone(self):
        gaze = BodyGazeController()
        near, far = [(0.8, 0.0)], [(3.1, 0.0)]
        pos = gaze.update(0.0, ROBOT, near, far, REST, REST)
        assert gaze.update(1.0, ROBOT, [], far, REST, pos) is None
        lowered = gaze.update(1.0 + SETTINGS.switch_delay, ROBOT, [], far, REST, pos)
        assert lowered < pos - 0.5

    def test_a_nearer_body_is_followed_at_once(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [], [(3.1, 0.0)], REST, REST - 1.0)
        assert gaze.update(1.0, ROBOT, [(0.8, 0.0)], [(3.1, 0.0)], REST, pos) > pos + 0.5

    def test_a_person_walking_away_is_followed_all_the_way(self):
        gaze = BodyGazeController()
        pos = gaze.update(0.0, ROBOT, [(0.8, 0.0)], [], REST, REST)
        now, distance = 0.0, 0.8
        while distance < 3.0:
            now, distance = now + 0.5, distance + 0.5
            moved = gaze.update(now, ROBOT, [(distance, 0.0)], [], REST, pos)
            pos = pos if moved is None else moved
        assert pos < REST + 0.2

    def test_a_head_never_moved_is_taken_to_the_seeking_pose(self):
        assert BodyGazeController().update(0.0, ROBOT, [], [], REST, None) == REST

    def test_without_a_robot_pose_nothing_is_commanded(self):
        assert BodyGazeController().update(0.0, None, [], [(1.0, 0.0)], REST, REST) is None


class TestConstantsFile:
    def test_a_seat_entry(self):
        seat = seat_from_literal({"seat": "bean_bag", "x": -0.8, "y": 2.2, "radius": 0.7})
        assert seat == Seat(BEAN_BAG, -0.8, 2.2, 0.7)
        assert seat.holds(-0.6, 2.33) and not seat.holds(1.0, 2.2)

    def test_a_seat_without_a_radius_gets_the_default(self):
        assert seat_from_literal({"seat": "chair", "x": 1, "y": 2}).radius == 0.6

    def test_a_malformed_seat_says_what_a_seat_is(self):
        with pytest.raises(ValueError, match="a seat is"):
            seat_from_literal({"seat": "chair", "X": 1.0, "Y": 2.0})

    def test_a_seat_decoded_as_a_point_is_refused(self):
        # What the loader makes of an entry spelled with 'X' and 'Y'.
        with pytest.raises(ValueError, match="a seat is"):
            seat_from_literal(object())

    def test_profiles_override_only_what_they_name(self):
        profiles = profiles_from_literals([{"body": "chair", "low": 0.3, "high": 1.2}])
        assert profiles[CHAIR] == (0.3, 1.2)
        assert profiles[STANDING] == BODY_PROFILES[STANDING]

    def test_an_upside_down_profile_is_refused(self):
        with pytest.raises(ValueError, match="not below"):
            profiles_from_literals([{"body": "chair", "low": 1.2, "high": 0.3}])

    @pytest.mark.parametrize(
        "name", ["Eto_behaviour_setting_constants.yaml", "behaviour_setting_constants.yaml"]
    )
    def test_the_shipped_leading_constants_describe_a_gaze(self, name):
        path = os.path.join(
            os.path.dirname(__file__),
            "..",
            "..",
            "mecanumbot_leading_behaviour",
            "config",
            name,
        )
        if not os.path.exists(path):
            pytest.skip("the leading constants are not checked out beside this package")
        params = pytest.importorskip("mecanumbot_bt_config.params")
        defaults = pytest.importorskip("mecanumbot_movement_behaviours.defaults")
        values = params.blackboard_values(
            params.load_params(path), defaults.MOVEMENT_DEFAULTS
        )
        controller = defaults.build_body_gaze(values)
        assert values["body_gaze_enabled"] is True
        assert set(controller.profiles) >= {STANDING, CHAIR, BEAN_BAG}
        for seat in controller.seats:
            assert seat.kind in controller.profiles


class TestRest:
    """With nothing to frame, the head goes to the fixed seeking pose."""

    def test_nothing_to_frame_is_the_seeking_pose(self):
        gaze = BodyGazeController()
        assert gaze.update(0.0, ROBOT, [], [], REST, None) == REST
        assert "seeking pose" in gaze.reason

    def test_a_target_wins_over_the_rest(self):
        gaze = BodyGazeController()
        rest = gaze.update(0.0, ROBOT, [], [], REST, None)
        near = gaze.update(1.0, ROBOT, [], [(0.8, 0.0)], REST, rest)
        assert near > rest + 0.5


class TestWedgeRange:
    """The nearest LiDAR return between a camera detection's two bearings."""

    # A 0..2pi scan, one beam per degree, as the LD08 driver publishes.
    ANGLE_MIN = 0.0
    STEP = math.radians(1.0)

    def scan(self, returns):
        ranges = [float("inf")] * 360
        for degree, value in returns.items():
            ranges[degree % 360] = value
        return ranges

    def test_a_wedge_across_the_axis_finds_returns_on_both_sides(self):
        ranges = self.scan({355: 2.0, 3: 2.5})
        bearing = math.radians
        assert wedge_range(ranges, self.ANGLE_MIN, self.STEP, bearing(-8), bearing(8), 0.3, 4.5) == 2.0

    def test_the_nearest_return_inside_decides(self):
        ranges = self.scan({10: 3.0, 12: 1.4, 40: 0.9})
        assert wedge_range(ranges, self.ANGLE_MIN, self.STEP, math.radians(5), math.radians(15), 0.3, 4.5) == 1.4

    def test_returns_out_of_range_and_inf_are_skipped(self):
        ranges = self.scan({10: 0.1, 11: 9.0, 12: float("nan")})
        assert wedge_range(ranges, self.ANGLE_MIN, self.STEP, math.radians(5), math.radians(15), 0.3, 4.5) is None

    def test_bearing_order_does_not_matter(self):
        ranges = self.scan({350: 2.2})
        a, b = math.radians(-15), math.radians(-5)
        assert wedge_range(ranges, 0.0, self.STEP, a, b, 0.3, 4.5) == wedge_range(
            ranges, 0.0, self.STEP, b, a, 0.3, 4.5
        ) == 2.2


class TestBehindAnOccluder:
    """
    Check the fourth target (2026-12-02).

    With nothing person-like in view, the head frames a head standing just
    behind the nearest thing in front of the camera.
    """

    HEAD = {STANDING: (1.25, 2.0)}
    ON = GazeSettings(occluder_enabled=True)
    ROBOT = (0.0, 0.0, 0.0)

    def test_off_by_default(self):
        assert gaze_targets(self.ROBOT, [], [], [], self.HEAD, NECK, SETTINGS, (), 1.5) == []

    def test_a_screen_puts_the_body_just_behind_it(self):
        (target,) = gaze_targets(self.ROBOT, [], [], [], self.HEAD, NECK, self.ON, (), 1.5)
        assert target.distance == pytest.approx(1.5 + self.ON.occluder_behind)
        assert (target.low, target.high) == (1.25, 2.0)

    def test_anything_person_like_comes_first(self):
        targets = gaze_targets(self.ROBOT, [], [(3.0, 0.0)], [], self.HEAD, NECK, self.ON, (), 1.5)
        assert [t.distance for t in targets] == [pytest.approx(3.0)]

    def test_a_return_too_near_or_too_far_is_no_target(self):
        assert gaze_targets(self.ROBOT, [], [], [], self.HEAD, NECK, self.ON, (), 0.5) == []
        assert gaze_targets(self.ROBOT, [], [], [], self.HEAD, NECK, self.ON, (), 9.0) == []

    def test_the_head_is_framed_over_the_screen(self):
        # A 1.5-2.0 m adult 0.5 m behind a screen 1.5 m off: their head band
        # is in the frame at the tilt the gaze chooses.
        controller = BodyGazeController(profiles=self.HEAD, settings=self.ON)
        pos, _ = controller.desired(self.ROBOT, [], [], view_range=1.5)
        low, high = NECK.visible_band(pos, 2.0)
        assert low <= 1.25 and high >= 2.0

    def test_a_nearer_screen_lifts_the_head(self):
        controller = BodyGazeController(profiles=self.HEAD, settings=self.ON)
        near, _ = controller.desired(self.ROBOT, [], [], view_range=1.0)
        far, _ = controller.desired(self.ROBOT, [], [], view_range=3.0)
        assert near > far
