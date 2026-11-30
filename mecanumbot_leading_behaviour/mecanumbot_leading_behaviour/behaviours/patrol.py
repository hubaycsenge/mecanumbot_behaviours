"""
The places the search patrol visits that the lead route does not.

The patrol that looks for a lost human walks the route's own checkpoints, so
it only ever looks from where the pair walked. A person who stepped behind a
screen off the route is hidden from every one of those places, and the patrol
turns round at each without seeing them. A **detour** is a place to search
from that the robot never leads anybody through: it is put into the patrol
between two route checkpoints and nowhere else.

A constants file lists them as

    patrol_detours:
      - "{'after': 8, 'x': 0.10, 'y': 2.20}"

`after` is the index of the route checkpoint the detour follows (0 is the
start; the target, the file's last checkpoint, is not part of the route).
The coordinates are spelled in lower case on purpose, as for `seats`: `X`/`Y`
is a route checkpoint, and the loader would turn the entry into a `Point` and
drop `after`.

No ROS here: `make_point` builds whatever the route's checkpoints are.
"""


def detour_from_literal(literal, route_length):
    """Return `(after, x, y)` from one constants-file entry, or raise ValueError."""
    try:
        after = int(literal["after"])
        x, y = float(literal["x"]), float(literal["y"])
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        raise ValueError(
            f"a patrol detour is {{'after': checkpoint index, 'x': .., 'y': ..}}; "
            f"got {literal!r} ({error})"
        ) from None
    if not 0 <= after < route_length:
        raise ValueError(
            f"patrol detour {literal!r}: 'after' must name a route checkpoint, "
            f"0..{route_length - 1}"
        )
    return after, x, y


def with_detours(route, detours, make_point):
    """
    Return the patrol: the route with each detour after its checkpoint.

    Several detours after one checkpoint are visited in the order the file
    lists them.
    """
    decoded = [detour_from_literal(entry, len(route)) for entry in detours or ()]
    patrol = []
    for index, checkpoint in enumerate(route):
        patrol.append(checkpoint)
        patrol.extend(make_point(x, y) for after, x, y in decoded if after == index)
    return patrol
