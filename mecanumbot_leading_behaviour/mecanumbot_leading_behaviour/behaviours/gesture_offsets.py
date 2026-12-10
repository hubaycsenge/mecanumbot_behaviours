"""
Play a gesture script's neck moves about wherever the head already is.

The dog tree's thank-you is a nod written as absolute neck positions (6.0,
7.0, 6.0, ...). Played as written it throws away the tilt the body gaze has
just found for the person's head, so the robot nods at a fixed height instead
of at them. `neck_about` keeps the script's shape -- each step's offset from
its first step -- and starts it from the current head. No ROS here, so the
rule is tested without a graph.

The nod must stay inside the neck's *safe* range, `body_gaze_min_pos` ..
`body_gaze_max_pos` in the constants (4.71 .. 7.41 since the neck was
re-seated on its servo), not the servo's nominal 2.0 .. 8.6: past it the neck
runs into its mechanical stop, the AX-12A shuts its torque off on overload,
and the head stays dead until the OpenCR is power-cycled. That happened on
2026-12-10, when a nod started from the gaze's 7.41 went to 8.41.
"""

NECK_MIN_POS = 4.71
NECK_MAX_POS = 7.41


def neck_about(base, positions, low=NECK_MIN_POS, high=NECK_MAX_POS):
    """
    Return `positions` shifted so the first one lands on `base`, kept in range.

    `base` None (the head has never been commanded) plays the script as
    written, clamped. A shifted script that would leave `[low, high]` is moved
    back inside it as a whole, so a nod from a head at the top of its range is
    the same nod made just below it rather than a flattened one; only a script
    taller than the range itself is clamped.
    """
    positions = [float(p) for p in positions]
    if not positions:
        return positions
    shift = 0.0 if base is None else float(base) - positions[0]
    top = max(positions) + shift
    bottom = min(positions) + shift
    if top > high:
        shift -= top - high
    elif bottom < low:
        shift += low - bottom
    return [max(low, min(high, p + shift)) for p in positions]
