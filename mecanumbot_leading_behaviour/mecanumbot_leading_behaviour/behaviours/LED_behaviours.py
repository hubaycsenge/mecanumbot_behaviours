"""LED signalling behaviours."""

import py_trees

from mecanumbot_msgs.srv import SetLedStatus

from mecanumbot_movement_behaviours.geometry import (
    bearing_to,
    distance_xy,
    normalize_angle,
)
from mecanumbot_movement_behaviours.ros_interfaces import (
    HEAD_LEVEL,
    AccessoryCommander,
    PeopleTracker,
    RobotPoseTracker,
    duration,
    now_seconds,
)
from mecanumbot_movement_behaviours.targets import (
    LAST_CHECKPOINT,
    TARGET,
    register_target_keys,
    resolve_target_position,
)

from mecanumbot_leading_behaviour.behaviours.defaults import (
    constant,
    register_param_keys,
)
from mecanumbot_leading_behaviour.behaviours.keys import LEADING_KEYS
from mecanumbot_leading_behaviour.behaviours.led_signals import (
    CORNERS,
    DIRECTION_MODES,
    DIRECTION_NONE,
    LEFT,
    RIGHT,
    STRAIGHT,
    direction_corners,
    facing_corners,
    lead_side,
    route_fill,
)

LED_SERVICE = "/mecanumbot/set_led_status"

# The three settings the lead signal switches between, by which way the light flows.
LEAD_KEYS = {
    STRAIGHT: "LED_lead_straight",
    LEFT: "LED_lead_left",
    RIGHT: "LED_lead_right",
}

# A dark panel: solid black.
OFF_MODE = 4
OFF_COLOR = 0


def copy_setting(setting):
    """Return a new `SetLedStatus` request with the same panels as `setting`."""
    request = SetLedStatus.Request()
    for corner in CORNERS:
        for field in ("mode", "color"):
            name = f"{corner}_{field}"
            setattr(request, name, getattr(setting, name))
    request.progress = setting.progress
    request.progress_color = setting.progress_color
    return request


def relative_bearing(pose_tracker, position):
    """Bearing [rad] of a map position in the robot's frame, left positive."""
    return normalize_angle(
        bearing_to(pose_tracker.position, position) - pose_tracker.yaw
    )

# Signalling mode -> the pair of blackboard keys holding its patterns and timings.
LED_KEYS = {
    "indicate_target": ("LED_indicate_target_seq", "LED_indicate_target_times"),
    "indicate_close_target": (
        "LED_indicate_close_target_seq",
        "LED_indicate_close_target_times",
    ),
    "catch_attention": ("LED_catch_attention_seq", "LED_catch_attention_times"),
    "thank": ("LED_thank_seq", "LED_thank_times"),
    "recognition": ("LED_recognition_seq", "LED_recognition_times"),
}


class LEDBehaviourSequence(py_trees.behaviour.Behaviour):
    """
    Play one timed LED pattern sequence from the blackboard.

    Each pattern is a `SetLedStatus` service call; the next one is only sent
    after the previous call returned and its hold time elapsed.

    An `addressed` sequence is meant for the person rather than the room: only
    the two panels on the half of the robot that faces them are lit, and the
    other two stay dark. Where the person is unknown, or `LED_address_person`
    is off in the constants file, all four play as written.
    """

    def __init__(self, name="LEDBehaviourSeq", mode="catch_attention", addressed=False):
        super().__init__(name)
        self.addressed = addressed
        if mode not in LED_KEYS:
            raise ValueError(
                f"unknown LED behaviour mode '{mode}', expected one of {sorted(LED_KEYS)}"
            )
        self.mode = mode
        self.seq_key, self.times_key = LED_KEYS[mode]

        self.blackboard = self.attach_blackboard_client(name=name)
        register_param_keys(self.blackboard, "LED_address_person", "sight_timeout")
        for seq_key, times_key in LED_KEYS.values():
            self.blackboard.register_key(
                key=seq_key, access=py_trees.common.Access.READ
            )
            self.blackboard.register_key(
                key=times_key, access=py_trees.common.Access.READ
            )

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.led_client = self.node.create_client(SetLedStatus, LED_SERVICE)
        self.pose = RobotPoseTracker(self.node) if self.addressed else None
        # The person the lights face is the one the fusion tracks, and only
        # while they are actually seen: `subject_pose` was kept forever and on
        # the robot was almost never published, so until 2026-10-21 the panels
        # either all lit or faced wherever DR-SPAAM last saw somebody.
        self.people = (
            PeopleTracker(self.node, constant(self.blackboard, "sight_timeout"))
            if self.addressed
            else None
        )
        self.logger.info(f"{self.name}: Setup complete")

    def initialise(self):
        self.lit_corners = self._corners_facing_person()
        self.index = 0
        self.next_send_time = None
        self.pending_call = None
        self.patterns = getattr(self.blackboard, self.seq_key)
        self.delays = getattr(self.blackboard, self.times_key)

    def update(self):
        if not self.patterns or not self.delays:
            self.feedback_message = f"no patterns configured for '{self.mode}'"
            return py_trees.common.Status.RUNNING

        now = self.node.get_clock().now()

        if self.pending_call is not None:
            if not self.pending_call.done():
                self.feedback_message = "waiting for the LED service"
                return py_trees.common.Status.RUNNING
            self.pending_call = None
            self.next_send_time = now + duration(self.delays[self.index - 1])
            return py_trees.common.Status.RUNNING

        if self.next_send_time is not None and now < self.next_send_time:
            self.feedback_message = f"step {self.index}/{len(self.patterns)}"
            return py_trees.common.Status.RUNNING

        if self.index >= len(self.patterns):
            self.node.get_logger().info(
                f"{self.name}: LED pattern '{self.mode}' completed"
            )
            return py_trees.common.Status.SUCCESS

        self.pending_call = self.led_client.call_async(
            self._addressed(self.patterns[self.index])
        )
        self.index += 1
        self.next_send_time = None
        return py_trees.common.Status.RUNNING

    def _corners_facing_person(self):
        """Return the panels to light, or None for all of them."""
        if not self.addressed or not constant(self.blackboard, "LED_address_person"):
            return None
        if self.pose.pose is None or not self.people.has_fresh_detection():
            return None
        person = self.people.last_seen_pose.position
        return facing_corners(relative_bearing(self.pose, person))

    def _addressed(self, pattern):
        if self.lit_corners is None:
            return pattern
        request = copy_setting(pattern)
        for corner in CORNERS:
            if corner not in self.lit_corners:
                setattr(request, f"{corner}_mode", OFF_MODE)
                setattr(request, f"{corner}_color", OFF_COLOR)
        return request


class HoldGrabbers(py_trees.behaviour.Behaviour):
    """
    Close the grabbers and keep them closed for the rest of the run; SUCCESS.

    From here on every neck command and gesture script closes the grabbers on
    `ball_grip_left` / `ball_grip_right` instead of moving them
    (`AccessoryCommander.hold_grip`): the neutral pair a head move fills in is
    open, and the dog tree's `indicate_target` waves the grabbers. The dog tree
    runs this the moment the ball is handed over, so it does not let go of it;
    the LED tree runs it on loading, so it commutes with its grabbers closed
    from start to end.
    """

    def __init__(self, name="HoldGrabbers"):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client(name=name)
        register_param_keys(self.blackboard, "ball_grip_left", "ball_grip_right")

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.accessories = AccessoryCommander(self.node)
        self.logger.info(f"{self.name}: Setup complete")

    def update(self):
        if not AccessoryCommander.holding():
            left = float(constant(self.blackboard, "ball_grip_left"))
            right = float(constant(self.blackboard, "ball_grip_right"))
            AccessoryCommander.hold_grip(left, right)
            neck = AccessoryCommander._last_neck_pos
            self.accessories.send(
                AccessoryCommander.level_pos if neck is None else neck, keep_mode=True
            )
            self.node.get_logger().info(
                f"{self.name}: closing the grabbers (gl_pos={left:.2f}, "
                f"gr_pos={right:.2f}) and holding them"
            )
        return py_trees.common.Status.SUCCESS


class LevelHead(py_trees.behaviour.Behaviour):
    """
    Park the head at the level pose, and return SUCCESS.

    The LED condition's head only moves while the robot is looking for the
    person, where the body gaze tilts it to the height the LiDAR expects them
    at. This ends that: it takes the head out of the seeking pose, so the gaze
    leaves it alone, and puts it back where the condition has always held it.
    Placed before the drive to the target, so the robot leads and signals with
    a still head.
    """

    def __init__(self, name="LevelHead"):
        super().__init__(name)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.accessories = AccessoryCommander(self.node)
        self.logger.info(f"{self.name}: Setup complete")

    def update(self):
        self.accessories.look(HEAD_LEVEL)
        return py_trees.common.Status.SUCCESS


class ResetLeadPacing(py_trees.behaviour.Behaviour):
    """
    Restart the leg budget after a check that the human is following; SUCCESS.

    In the dog-inspired tree the look back does this (`GlanceBack`). The LED and
    Control conditions have no look back, so without it `FollowRoute` would
    find a check-in owed after every checkpoint and drive one at a time.
    """

    def __init__(self, name="ResetLeadPacing"):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client(name=name)
        LEADING_KEYS.register(
            self.blackboard,
            py_trees.common.Access.WRITE,
            "checkpoints_since",
            "last_check_in",
        )

    def setup(self, **kwargs):
        self.node = kwargs["node"]

    def update(self):
        self.blackboard.set(LEADING_KEYS.checkpoints_since, 0)
        self.blackboard.set(LEADING_KEYS.last_check_in, now_seconds(self.node))
        return py_trees.common.Status.SUCCESS


class CheckSubjectNearRobot(py_trees.behaviour.Behaviour):
    """
    SUCCESS when a person in view stands within the following threshold of the robot.

    The threshold is `Dog_following_max_threshold`, the same number the
    dog-inspired tree asks "is the human with the robot" with before it shows
    the target, so the two conditions agree on what near means and the web
    GUI's behaviour page sets it for both. What decides which signal the person gets at the end of the route. Somebody
    this close can read which panels are lit, so they are shown where the
    target is; somebody further off, or nobody in view, is a person the robot
    goes to and asks for attention first. FAILURE in both of those cases, and
    never RUNNING: it is a question, not a wait.
    """

    def __init__(self, name="CheckSubjectNearRobot"):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client(name=name)
        register_param_keys(self.blackboard)
        self.blackboard.register_key(
            "Dog_following_max_threshold", access=py_trees.common.Access.READ
        )

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.pose = RobotPoseTracker(self.node)
        self.people = PeopleTracker(
            self.node, float(constant(self.blackboard, "sight_timeout"))
        )
        self.logger.info(f"{self.name}: Setup complete")

    def update(self):
        near = float(self.blackboard.Dog_following_max_threshold)
        if self.pose.pose is None or not self.people.has_fresh_detection():
            self.node.get_logger().info(f"{self.name}: nobody in view")
            return py_trees.common.Status.FAILURE
        distance = distance_xy(self.pose.position, self.people.last_seen_pose.position)
        if distance <= near:
            self.node.get_logger().info(
                f"{self.name}: person is near ({distance:.2f} m <= {near:.2f} m)"
            )
            return py_trees.common.Status.SUCCESS
        self.node.get_logger().info(
            f"{self.name}: person is {distance:.2f} m away (near is {near:.2f} m)"
        )
        return py_trees.common.Status.FAILURE


class LEDLeadSignal(py_trees.behaviour.Behaviour):
    """
    Keep the LEDs signalling for as long as the robot drives to a place.

    Two things are shown at once, on all four panels. The light *flows*: ahead
    while the destination is ahead, and towards its side once it is more than
    `LED_lead_straight_band` off the robot's heading (`LED_lead_direction:
    none` keeps it flowing ahead throughout). And the panels *fill* with
    `LED_lead_progress_color`, one LED per eighth of the route from its first
    checkpoint to its last (`route_fill`), so how far there is to go can be read
    at any moment rather than only when it changes. Measured along the route,
    the fill carries over from one leg to the next; until 2026-12-02 each leg
    measured its own straight-line start, and the bar emptied at every
    checkpoint.

    The behaviour never finishes by itself -- it is the companion of a drive in
    a parallel, and ends when the drive does. The LED controller holds a
    setting until it is sent another, so the service is only called when what
    is shown has to change. The fill never goes back: a detour that takes the
    robot further from the destination leaves the bar where it was.
    """

    def __init__(self, name="LEDLeadSignal", target_type=LAST_CHECKPOINT):
        super().__init__(name)
        self.target_type = target_type
        self.blackboard = self.attach_blackboard_client(name=name)
        register_target_keys(self.blackboard, LEADING_KEYS)
        register_param_keys(self.blackboard)
        for key in LEAD_KEYS.values():
            self.blackboard.register_key(key=key, access=py_trees.common.Access.READ)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.led_client = self.node.create_client(SetLedStatus, LED_SERVICE)
        self.pose = RobotPoseTracker(self.node)
        self.logger.info(f"{self.name}: Setup complete")

    def initialise(self):
        self.direction = constant(self.blackboard, "LED_lead_direction")
        if self.direction not in DIRECTION_MODES:
            raise ValueError(
                f"unknown LED_lead_direction '{self.direction}', "
                f"expected one of {DIRECTION_MODES}"
            )
        self.band = float(constant(self.blackboard, "LED_lead_straight_band"))
        self.progress_color = int(constant(self.blackboard, "LED_lead_progress_color"))
        self.stop_distance = float(constant(self.blackboard, "route_stop_distance"))
        self.side = STRAIGHT
        self.fill = 0
        self.shown = None
        self.pending_call = None

    def update(self):
        destination = resolve_target_position(
            self.blackboard, self.target_type, keys=LEADING_KEYS
        )
        if self.pose.pose is None or destination is None:
            self.feedback_message = "waiting for a pose and a destination"
            return py_trees.common.Status.RUNNING

        self.fill = max(
            self.fill,
            route_fill(
                self.blackboard.get(LEADING_KEYS.checkpoints),
                self.blackboard.get(LEADING_KEYS.current_checkpoint),
                self.pose.position,
                self.stop_distance,
            ),
        )
        if self.direction != DIRECTION_NONE:
            self.side = lead_side(
                relative_bearing(self.pose, destination), self.band, self.side
            )

        self.feedback_message = f"{self.side}, {self.fill} LEDs of progress"
        if self.pending_call is not None:
            if not self.pending_call.done():
                return py_trees.common.Status.RUNNING
            self.pending_call = None
        if (self.side, self.fill) != self.shown:
            self.pending_call = self.led_client.call_async(self._setting())
            self.shown = (self.side, self.fill)
        return py_trees.common.Status.RUNNING

    def _setting(self):
        setting = getattr(self.blackboard, LEAD_KEYS[self.side])
        if isinstance(setting, list):
            setting = setting[0]
        request = copy_setting(setting)
        request.progress = self.fill
        request.progress_color = self.progress_color
        return request


class LEDTargetDirection(py_trees.behaviour.Behaviour):
    """
    Blink the panels that point at a place, for `LED_direction_hold` seconds.

    For telling somebody where the target is while the robot faces *them*: the
    panels on the target's side blink `LED_direction_color`, and the others
    show `LED_direction_base_color` (black, so only the pointing ones are lit).
    Which panels point is `led_signals.direction_corners`.

    SUCCESS when the time is up, with the lights dark again. The service is
    called when the pointing panels change, which for a robot standing still is
    once.
    """

    def __init__(self, name="LEDTargetDirection", target_type=TARGET):
        super().__init__(name)
        self.target_type = target_type
        self.blackboard = self.attach_blackboard_client(name=name)
        register_target_keys(self.blackboard, LEADING_KEYS)
        register_param_keys(self.blackboard)
        self.shown = None

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.led_client = self.node.create_client(SetLedStatus, LED_SERVICE)
        self.pose = RobotPoseTracker(self.node)
        self.logger.info(f"{self.name}: Setup complete")

    def initialise(self):
        self.mode = int(constant(self.blackboard, "LED_direction_mode"))
        self.color = int(constant(self.blackboard, "LED_direction_color"))
        self.base_color = int(constant(self.blackboard, "LED_direction_base_color"))
        self.spread = float(constant(self.blackboard, "LED_direction_spread"))
        self.hold = duration(constant(self.blackboard, "LED_direction_hold"))
        self.start_time = self.node.get_clock().now()
        self.pointing = ()
        self.shown = None
        self.pending_call = None

    def update(self):
        if self.node.get_clock().now() - self.start_time >= self.hold:
            self._go_dark()
            self.node.get_logger().info(f"{self.name}: direction signal completed")
            return py_trees.common.Status.SUCCESS

        destination = resolve_target_position(
            self.blackboard, self.target_type, keys=LEADING_KEYS
        )
        if self.pose.pose is None or destination is None:
            self.feedback_message = "waiting for a pose and a target"
            return py_trees.common.Status.RUNNING

        self.pointing = direction_corners(
            relative_bearing(self.pose, destination), self.spread, self.pointing
        )
        self.feedback_message = f"target towards {'+'.join(self.pointing)}"
        if self.pending_call is not None:
            if not self.pending_call.done():
                return py_trees.common.Status.RUNNING
            self.pending_call = None
        if self.pointing != self.shown:
            self.pending_call = self.led_client.call_async(self._setting())
            self.shown = self.pointing
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.INVALID:
            self._go_dark()

    def _setting(self):
        request = SetLedStatus.Request()
        for corner in CORNERS:
            pointing = corner in self.pointing
            setattr(request, f"{corner}_mode", self.mode)
            setattr(
                request, f"{corner}_color", self.color if pointing else self.base_color
            )
        return request

    def _go_dark(self):
        if self.shown is None:
            return
        self.shown = None
        request = SetLedStatus.Request()
        for corner in CORNERS:
            setattr(request, f"{corner}_mode", OFF_MODE)
            setattr(request, f"{corner}_color", OFF_COLOR)
        self.led_client.call_async(request)
