"""
Play a gesture script's neck moves about wherever the head already is.

The dog tree's thank-you is a nod written as absolute neck positions (6.0,
7.0, 6.0, ...). Played as written it throws away the tilt the body gaze has
just found for the person's head, so the robot nods at a fixed height instead
of at them. `neck_about` keeps the script's shape -- each step's offset from
its first step -- and starts it from the current head. No ROS here, so the
rule is tested without a graph.
"""

NECK_MIN_POS = 2.0
NECK_MAX_POS = 8.6


def neck_about(base, positions, low=NECK_MIN_POS, high=NECK_MAX_POS):
    """
    Return `positions` shifted so the first one lands on `base`, clamped.

    `base` None (the head has never been commanded) plays the script as
    written. A shifted step past the neck's range is clamped to it, so a nod
    from a head already near the top flattens rather than commanding a
    position the servo cannot reach.
    """
    positions = [float(p) for p in positions]
    if not positions or base is None:
        return positions
    shift = float(base) - positions[0]
    return [max(low, min(high, p + shift)) for p in positions]
