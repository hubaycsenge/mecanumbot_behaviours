"""
Pointing the head at the body the LiDAR says should be there.

The camera sits about 0.23 m off the floor behind a lens that sees 30 degrees
top to bottom, so there is no one tilt that shows it a person. With the head
lifted to the seeking pose it sees a standing person's legs when they are close,
and only the face of somebody sitting low, at the bottom edge of the frame; with
it level it sees somebody on a bean bag and loses every standing head inside
four metres. The bags of 2026-09-30 have both: the robot looking at a pair of
jeans from 0.7 m, and turning past a person on the bean bag for a minute and a
half. The seeking pose has been 7.0 and 6.0 in the constants file, and the robot
ran those trials at 6.5; each is right for one of the two and wrong for the
other.

What decides the right tilt is **how far away the body is and how tall it is
expected to be**, and the robot knows both before the camera has seen anything:

* the LiDAR says how far. The nearer the body, the further up the head has to
  look to keep its middle in the frame;
* a body is expected to be a **standing** one, 1.5 to 2 m tall -- except where
  the room says otherwise. A **seat** is a known place in the map where a body
  is lower: a chair, a bean bag. A body found there is looked for at the height
  a sitting person is.

**One rule, throughout** (2026-11-27): the head frames the body the robot
expects, taken from the first of

1. the **tracked participant** -- the first person the fusion tracks, the one
   the behaviour leads -- at any bearing, so that a turn onto them ends with
   the head already at their height;
2. else the **LiDAR candidates** in view (`lidar_candidates`, published by the
   fusion node: person-sized and not part of the mapped room), nearest first;
3. else the **LiDAR returns inside the wedge of a camera detection**: the camera
   has seen somebody the fusion could not place, and the nearest return
   between its two bearings says how far off they are.

4. else, **only where `occluder_enabled`** (2026-12-02, the dog-inspired
   leading tree's look back), the **nearest LiDAR return across the camera's
   view**, plus `occluder_behind`: whoever the camera could see in that
   direction stands at that range or beyond it, and somebody behind a screen
   stands just behind it. The LiDAR cannot see a person behind a screen at all
   -- the stress session's 44 frames of a participant behind an occluder were
   29.5 % "camera aimed above" -- but it does see the screen, and the head of
   an adult standing behind it is what shows over the top.

With none of these the head goes to the fixed seeking pose. Until 2026-11-27
the place the subject was last seen was a target too, framed as a body hidden
behind something (`OCCLUDED`, the part from 1.0 to 1.75 m), and so was the
rest: a hidden body 2 m off. In the stress session of that morning those
framings aimed the camera above a participant standing in the open in 15 of
the 125 labelled frames that had them in view, and in 3 of the 5 look backs
that missed them. An empty seat is no longer a target either.

Each thing in view asks for a band of heights to be in the frame -- the whole
body, from the floor to the top of the head -- which at its range is an
interval of tilts. The head looks at the **middle height** of the first
target's band -- for a standing body that fits, from ~3.5 m out, its
waist -- moved as little as it must
be to keep the others in frame too. A body too tall for the frame at its range
-- a standing adult inside ~3 m -- **keeps its head in frame**, the top of the
band `frame_margin` below the top of the picture, and shows as much of the body
below it as fits: face, shoulders, arms and hips, which is what the person is
recognised and attended to by.

That is the third answer to the too-tall body. Until 2026-10-19 the band was
hips to head and the top was kept; close in, that pointed the camera at the
ceiling (the 2026-10-16 pilot), and the answer then was to look at the waist.
But the neck model of that time aimed every gaze ~24 deg higher than intended
-- found and fixed on 2026-10-21 -- so the ceiling was the calibration, not the
rule. Looking at the waist on the corrected neck cut the head off everybody
inside ~3 m, and at 2.7 m tilted the head *below* the driving level: in the
2026-11-26 trials the look back found a person at 1.5 m framed from the knees
to the shoulders, and the head did not visibly rise for anybody.

No ROS here. `ros_interfaces.BodyGaze` feeds this the robot's pose, the tracked
people and the candidates, and sends what it returns.
"""

import math
from dataclasses import dataclass

STANDING = "standing"
CHAIR = "chair"
BEAN_BAG = "bean_bag"

# The band of heights [m] a body of each kind occupies: from the floor, where
# the feet are, to the top of the head. Standing is an adult of 1.5 to 2 m,
# taken at the middle; the seated ones are what the bags of 2026-09-30
# measured, with room above -- the head at ~1.1 m on the chair by the wall,
# the nose at ~0.55 m on the bean bag. The head is aimed at the middle of the
# band's height when the band fits the frame: somebody on a chair is looked at
# around the lap, somebody on the bean bag around the chest. A standing person
# inside ~3.5 m does not fit, and is framed from the top of the head down.
#
BODY_PROFILES = {
    STANDING: (0.0, 1.75),
    CHAIR: (0.0, 1.30),
    BEAN_BAG: (0.0, 0.75),
}

FULL_TURN = 2.0 * math.pi


@dataclass(frozen=True)
class NeckModel:
    """
    Which way the camera looks for a neck position, and back.

    `n_pos` is the servo position in the units the trees command (board ticks
    over 100). The numbers are the ones `mecanumbot_sensorprocess_smart` places
    a ball with (`ball.neck.*`) and `mecanumbot_deep3r` reconstructs with:
    0.005061 rad per tick, the lens level at ~505 ticks and so looking 27.5
    degrees up at 600 (2026-10-21; it was 4.7, which aimed every gaze ~24
    degrees higher than intended -- at the ceiling, close in). They describe
    the same servo, so change all three or none.
    """

    level_pos: float = 6.0
    pitch_at_level: float = math.radians(27.5)
    rad_per_pos: float = 0.5061
    min_pos: float = 2.0
    max_pos: float = 8.6
    # Where the lens is: metres above the floor (it moves by a centimetre over
    # the whole tilt range, which is ignored) and metres ahead of the LiDAR,
    # which is where every range here is measured from.
    camera_height: float = 0.23
    camera_forward: float = 0.13
    # The lens: 51 degrees across (measured 2026-09-15), 16:9.
    hfov: float = math.radians(51.0)
    vfov: float = math.radians(30.0)

    def pitch(self, pos):
        """Return the camera's tilt [rad, up positive] at a neck position."""
        return self.pitch_at_level + (float(pos) - self.level_pos) * self.rad_per_pos

    def pos(self, pitch):
        """Return the neck position for a tilt, inside what the servo can do."""
        pos = self.level_pos + (float(pitch) - self.pitch_at_level) / self.rad_per_pos
        return max(self.min_pos, min(self.max_pos, pos))

    def visible_band(self, pos, distance):
        """Return the heights [m] in frame at `distance` from the LiDAR."""
        reach = max(float(distance) - self.camera_forward, 0.05)
        pitch = self.pitch(pos)
        return (
            self.camera_height + reach * math.tan(pitch - self.vfov / 2.0),
            self.camera_height + reach * math.tan(pitch + self.vfov / 2.0),
        )


@dataclass(frozen=True)
class Seat:
    """
    A place in the map where a body is lower than a standing one.

    `kind` names the body profile; `low` and `high` override it for a seat that
    is neither of the usual ones. `radius` is how far from `(x, y)` something
    still counts as being on the seat -- generous, because a bean bag is not
    where it was last week: the one in the ethology lab is 0.5 m from where the
    map has it.
    """

    kind: str
    x: float
    y: float
    radius: float = 0.6
    low: float = None
    high: float = None

    def holds(self, x, y):
        """Say whether a map point is on this seat."""
        return math.hypot(float(x) - self.x, float(y) - self.y) <= self.radius


def seat_from_literal(literal):
    """
    Build a :class:`Seat` from a constants-file entry.

    An entry is `{'seat': 'bean_bag', 'x': -0.7, 'y': 2.25, 'radius': 0.7}`,
    with `radius`, `low` and `high` optional. The coordinates are spelled in
    lower case on purpose: `X`/`Y` is a route checkpoint, and the loader would
    turn the entry into a `Point` and drop everything else in it.
    """
    try:
        return Seat(
            kind=str(literal["seat"]),
            x=float(literal["x"]),
            y=float(literal["y"]),
            radius=float(literal.get("radius", Seat.radius)),
            low=None if literal.get("low") is None else float(literal["low"]),
            high=None if literal.get("high") is None else float(literal["high"]),
        )
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        raise ValueError(
            f"a seat is {{'seat': kind, 'x': .., 'y': ..}} and optionally "
            f"'radius', 'low', 'high'; got {literal!r} ({error})"
        ) from None


def profiles_from_literals(literals):
    """
    Build the body profiles from constants-file entries.

    Each entry is `{'body': 'chair', 'low': 0.4, 'high': 1.3}`. Kinds a file
    does not mention keep the packaged band, so a file only lists what it means
    to change.
    """
    profiles = dict(BODY_PROFILES)
    for literal in literals or ():
        try:
            low, high = float(literal["low"]), float(literal["high"])
            kind = str(literal["body"])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(
                f"a body profile is {{'body': kind, 'low': .., 'high': ..}}; "
                f"got {literal!r} ({error})"
            ) from None
        if not low < high:
            raise ValueError(f"body profile '{kind}': low {low} is not below high {high}")
        profiles[kind] = (low, high)
    return profiles


@dataclass(frozen=True)
class GazeTarget:
    """Something to keep in frame: a body between two heights, at a range."""

    distance: float
    low: float
    high: float
    label: str


@dataclass(frozen=True)
class GazeSettings:
    """The tunables of the gaze; the constants file spells them `body_gaze_*`."""

    # Metres from the robot within which a body is worth tilting the head for.
    # Further off a whole person fits in the frame at any moderate tilt.
    max_range: float = 4.5
    # Nearer than this is the robot's own gripper, or a LiDAR artefact.
    min_range: float = 0.3
    # Radians beyond the edge of the picture a target is still attended to, so
    # the head is already at the right height as a turn brings it into shot.
    view_margin: float = math.radians(12.0)
    # Radians kept clear at the top and bottom of the frame: a body whose head
    # touches the edge is a truncated box.
    frame_margin: float = math.radians(3.0)
    # The neck positions the gaze may command.
    # Tilts of -9.8 and +68.5 deg; 5.5 and 8.2 before the 2026-10-21
    # recalibration put the lens level at ~505 rather than ~584.
    min_pos: float = 4.71
    max_pos: float = 7.41
    # Smallest change worth a command [n_pos; 0.1 is ~3 degrees], and the
    # shortest time between two [s]. Without them the head would follow the
    # range noise of whatever it is looking at.
    deadband: float = 0.1
    min_interval: float = 0.4
    # Seconds with nothing in view before the head goes back to the seeking
    # pose, so a target that drops out for one scan does not make it nod.
    release_delay: float = 1.0
    # A target more than `switch_jump` metres further off than the one the
    # head is on is another body, and it is only followed once it has been the
    # nearest for `switch_delay` seconds. A person at arm's length drops out of
    # the detections for a second at a time, and without this the head went
    # down to whatever stood behind them and straight back up, every few
    # seconds (the LED-condition run of 2026-10-05: 7.7 -> 6.5 -> 7.7 between a
    # person at 0.8 m and a candidate at 3.1 m). A nearer body is followed at
    # once: that is the one about to leave the top of the frame.
    switch_jump: float = 0.8
    switch_delay: float = 2.0
    # The camera's bearings are turned into the LiDAR's by this offset [rad],
    # and widened by `wedge_margin` on each side, before the scan is read
    # between them -- the fusion node's `camera_bearing_offset_deg` and
    # `wedge_margin_deg`, measured on this robot.
    camera_bearing_offset: float = math.radians(-7.5)
    wedge_margin: float = math.radians(4.0)
    # The fourth target (module docstring): off by default. Returns nearer
    # than `occluder_min_range` [m] are the robot's own gripper or a chair leg
    # it is about to pass, and a body is expected `occluder_behind` [m] beyond
    # the return -- the fusion node's `obstacle_buffer_x`.
    occluder_enabled: bool = False
    occluder_min_range: float = 0.8
    occluder_behind: float = 0.5


def tilt_interval(neck, target, frame_margin):
    """
    Return `(lowest, highest, ideal)` tilt [rad] that keeps a target in frame.

    The band between `target.low` and `target.high` subtends an interval of
    elevations at its range; any tilt that puts both ends inside the frame
    (less the margin) will do, and the ideal is the one that looks at the
    band's middle height. A band taller than the frame has no such tilt, and
    then its top is kept: the head of a standing person, with as much body
    below it as fits (see the module docstring for the history). The middle
    *height* rather than the middle *angle*, because up close perspective pulls
    the angular middle down to the knees.
    """
    reach = max(target.distance - neck.camera_forward, 0.2)
    bottom = math.atan2(target.low - neck.camera_height, reach)
    top = math.atan2(target.high - neck.camera_height, reach)
    half = neck.vfov / 2.0 - frame_margin
    middle = math.atan2((target.low + target.high) / 2.0 - neck.camera_height, reach)
    lowest = top - half
    highest = bottom + half
    if lowest > highest:
        return lowest, lowest, lowest
    return lowest, highest, max(lowest, min(highest, middle))


def choose_tilt(neck, targets, frame_margin):
    """
    Return the tilt [rad] for a list of targets, most important first.

    The first target is always satisfied. Each later one narrows the choice if
    it can be satisfied as well and is passed over if it cannot: the head has
    one axis, and a person at 1 m and one at 3 m are not both in a 30 degree
    frame.
    """
    lowest, highest, ideal = tilt_interval(neck, targets[0], frame_margin)
    for target in targets[1:]:
        low, high, _ = tilt_interval(neck, target, frame_margin)
        if max(lowest, low) <= min(highest, high):
            lowest, highest = max(lowest, low), min(highest, high)
    return max(lowest, min(highest, ideal))


def _bearing_offset(robot, x, y):
    """Return how far off the robot's heading a map point is [rad, unsigned]."""
    bearing = math.atan2(y - robot[1], x - robot[0]) - robot[2]
    return abs((bearing + math.pi) % (2.0 * math.pi) - math.pi)


def wedge_range(ranges, angle_min, angle_increment, bearing_a, bearing_b,
                min_range, max_range):
    """
    Return the nearest LiDAR return between two bearings [m], or None.

    The bearings are in the LiDAR's frame, signed, positive to the left; the
    scan is compared modulo a full turn, so it does not matter whether the
    driver publishes -pi..pi or 0..2pi (`scan_wedge.py` in the fusion package
    has the history). Returns outside `min_range`..`max_range`, inf and NaN
    are skipped.
    """
    low, high = min(bearing_a, bearing_b), max(bearing_a, bearing_b)
    width = high - low
    nearest = None
    for index, value in enumerate(ranges):
        if not (math.isfinite(value) and min_range <= value <= max_range):
            continue
        beam = angle_min + angle_increment * index
        if width < FULL_TURN and (beam - low) % FULL_TURN > width:
            continue
        if nearest is None or value < nearest:
            nearest = value
    return nearest


def gaze_targets(
    robot,
    people,
    candidates,
    seats,
    profiles,
    neck=None,
    settings=None,
    wedges=(),
    view_range=None,
):
    """
    Return what to tilt the head for, most important first.

    `robot` is `(x, y, yaw)` in the map; `people` are the map positions the
    fusion is tracking, the participant first; `candidates` the ones the LiDAR
    only suspects; `wedges` the ranges [m] of the nearest LiDAR return inside
    each camera detection's wedge (`wedge_range`). The first of these that has
    anything within range decides (see the module docstring):

    1. the tracked participant, `people[0]`, at any bearing;
    2. the candidates in view, nearest first;
    3. the camera detections' wedges, nearest first;
    4. with `settings.occluder_enabled`, a standing body `occluder_behind`
       beyond `view_range`, the nearest return across the camera's view.

    A body on a seat is looked for at that seat's height.
    """
    neck = neck or NeckModel()
    settings = settings or GazeSettings()
    profiles = profiles or BODY_PROFILES
    half_view = neck.hfov / 2.0 + settings.view_margin

    def in_range(x, y):
        distance = math.hypot(x - robot[0], y - robot[1])
        if not settings.min_range <= distance <= settings.max_range:
            return None
        return distance

    def in_view(x, y):
        return _bearing_offset(robot, x, y) <= half_view

    def seat_of(x, y):
        on = [seat for seat in seats if seat.holds(x, y)]
        if not on:
            return None
        return min(on, key=lambda seat: math.hypot(x - seat.x, y - seat.y))

    def band(seat):
        if seat is None:
            return profiles.get(STANDING, BODY_PROFILES[STANDING])
        low, high = profiles.get(seat.kind, profiles.get(STANDING, BODY_PROFILES[STANDING]))
        return (
            low if seat.low is None else seat.low,
            high if seat.high is None else seat.high,
        )

    def target(x, y, what, distance):
        seat = seat_of(x, y)
        low, high = band(seat)
        posture = STANDING if seat is None else seat.kind
        return GazeTarget(distance, low, high, f"{what} ({posture}) at {distance:.1f} m")

    if people:
        x, y = people[0]
        distance = in_range(x, y)
        if distance is not None:
            what = "the tracked participant" + ("" if in_view(x, y) else ", out of view")
            return [target(x, y, what, distance)]

    suspected = []
    for x, y in candidates:
        distance = in_range(x, y)
        if distance is not None and in_view(x, y):
            suspected.append((distance, x, y))
    if suspected:
        return [target(x, y, "a LiDAR candidate", d) for d, x, y in sorted(suspected)]

    low, high = profiles.get(STANDING, BODY_PROFILES[STANDING])
    in_wedges = [
        GazeTarget(r, low, high, f"the LiDAR in a camera detection's wedge ({STANDING}) at {r:.1f} m")
        for r in sorted(wedges)
        if settings.min_range <= r <= settings.max_range
    ]
    if in_wedges or not settings.occluder_enabled or view_range is None:
        return in_wedges
    if not settings.occluder_min_range <= view_range <= settings.max_range:
        return []
    behind = view_range + settings.occluder_behind
    return [
        GazeTarget(
            behind, low, high,
            f"whoever stands behind the nearest return in view ({STANDING}) at {behind:.1f} m",
        )
    ]


class BodyGazeController:
    """
    The gaze's state: what the head was last told, and when it last had a target.

    `update()` returns the neck position to command now, or None to leave the
    head alone, and leaves a description of what it is looking at in `reason`.
    """

    def __init__(self, seats=(), profiles=None, neck=None, settings=None):
        self.seats = tuple(seats)
        self.profiles = dict(profiles or BODY_PROFILES)
        self.neck = neck or NeckModel()
        self.settings = settings or GazeSettings()
        self.reason = ""
        self._last_command = None
        self._last_target = None
        # How far off the body the head is on stands, and since when a further
        # one has been the nearest instead.
        self._followed_distance = None
        self._further_since = None

    def desired(self, robot, people, candidates, wedges=(), view_range=None):
        """Return `(neck position, why)` for what is in view, or `(None, "")`."""
        pos, why, _ = self._desired(robot, people, candidates, wedges, view_range)
        return pos, why

    def _desired(self, robot, people, candidates, wedges=(), view_range=None):
        """Return `(neck position, why, distance of the first target)`."""
        targets = gaze_targets(
            robot,
            people,
            candidates,
            self.seats,
            self.profiles,
            self.neck,
            self.settings,
            wedges,
            view_range,
        )
        if not targets:
            return None, "", None
        tilt = choose_tilt(self.neck, targets, self.settings.frame_margin)
        pos = self.neck.pos(tilt)
        pos = max(self.settings.min_pos, min(self.settings.max_pos, pos))
        return round(pos, 2), targets[0].label, targets[0].distance

    def rest(self, rest_pos):
        """
        Return `(neck position, why)` for when there is no body to frame.

        The fixed seeking pose. Until 2026-11-27 this could be a body expected
        behind an occluder at `rest_distance`; see the module docstring.
        """
        return float(rest_pos), "nothing in view, seeking pose"

    def _is_passing_switch(self, now, distance):
        """Say whether a further body has not yet been the nearest for long enough."""
        followed = self._followed_distance
        if followed is None or distance - followed <= self.settings.switch_jump:
            self._further_since = None
            return False
        if self._further_since is None:
            self._further_since = now
        return now - self._further_since < self.settings.switch_delay

    def update(
        self, now, robot, people, candidates, rest_pos, current_pos, wedges=(),
        view_range=None,
    ):
        """
        Return the neck position to command, or None.

        `rest_pos` is where the head goes with nothing to look at -- the
        seeking pose -- and `current_pos` the last position it was commanded
        to, None if it has never been moved. `wedges` are the ranges of the
        LiDAR inside each camera detection's wedge (`wedge_range`).
        """
        if robot is None:
            return None
        wanted, why, distance = self._desired(
            robot, people, candidates, wedges, view_range
        )
        if wanted is None:
            held = self._last_target is not None and (
                now - self._last_target < self.settings.release_delay
            )
            if held:
                return None
            wanted, why = self.rest(rest_pos)
            self._followed_distance = None
            self._further_since = None
        else:
            self._last_target = now
            if self._is_passing_switch(now, distance):
                return None
            self._followed_distance = distance
            self._further_since = None

        if current_pos is not None and (
            abs(wanted - float(current_pos)) < self.settings.deadband
        ):
            return None
        if self._last_command is not None and (
            now - self._last_command < self.settings.min_interval
        ):
            return None
        self._last_command = now
        self.reason = why
        return wanted
