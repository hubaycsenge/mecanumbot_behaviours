"""
Scaffolding shared by the executable leading trees.

Finding the constants file and spinning the tree are `mecanumbot_bt_config`'s
job; what is left here is what belongs to *these* trees -- the package their
constants are packaged in, the node name they register under, and the lost-human
recovery branch every one of them builds.
"""

import py_trees

from mecanumbot_bt_config import tree_runner
from mecanumbot_movement_behaviours.targets import LAST_SIGHTING, PATROL
from mecanumbot_movement_behaviours.turning import Spin360

from mecanumbot_leading_behaviour.behaviours.route_behaviours import (
    Approach,
    ManageSearchCheckpoint,
    PatrolToLastSighting,
    WaitForPerson,
)

PACKAGE_NAME = "mecanumbot_leading_behaviour"

# All trees register under this node name, which is also the root key the
# constants files happen to be nested under -- though nothing depends on the two
# matching any more, because the loader reads the root key off the file.
NODE_NAME = "bottom_up_tree_node"


def resolve_yaml_path(tree_name, default_filename):
    """`--yaml_path`, else `YAML_PATH` / `BEHAVIOUR_YAML_PATH`, else the packaged file."""
    return tree_runner.resolve_yaml_path(tree_name, PACKAGE_NAME, default_filename)


def build_params(yaml_path):
    """Read the constants file for the values needed while building the tree."""
    return tree_runner.build_params(yaml_path)


def create_recover_lost_sequence(ID="", look_down=True):
    """
    Search for a human who stopped following.

    Scan a full circle, step to the next search place, drive there, repeat.
    The parallel ends the moment somebody is spotted.

    The first place driven to is where the human was last seen, when that is
    far enough away (`search_last_seen_min_distance`); the route's checkpoints
    follow. If nav2 cannot get there the patrol goes on to the checkpoints
    rather than failing (2026-11-27). Every stop gets a full scan: the
    no-repeat guard of 2026-11-27 (`LookedRoundHere`, 0.6 m / 60 s) was removed
    the same day.

    `look_down=False` is for a condition whose head must not nod: the wait then
    never drops the head onto a face at the bottom of the frame.
    """
    scan = Spin360(name=ID + "FullCircleScan")

    # A last sighting nav2 cannot reach is not a reason to stop searching.
    to_last_sighting = py_trees.composites.Sequence(
        name=ID + "ToLastSightingSeq", memory=True
    )
    to_last_sighting.add_children(
        [
            PatrolToLastSighting(name=ID + "NextIsLastSighting"),
            py_trees.decorators.FailureIsSuccess(
                name=ID + "TryLastSighting",
                child=Approach(
                    name=ID + "GoToLastSighting", target_type=LAST_SIGHTING
                ),
            ),
        ]
    )
    go_on = py_trees.composites.Selector(name=ID + "GoToSearchPlace", memory=True)
    go_on.add_children(
        [
            to_last_sighting,
            Approach(name=ID + "GoToSearchCheckpoint", target_type=PATROL),
        ]
    )

    patrol = py_trees.composites.Sequence(name=ID + "SearchSequence", memory=True)
    patrol.add_children(
        [
            scan,
            ManageSearchCheckpoint(name=ID + "UpdateSearchIndex"),
            go_on,
        ]
    )

    recovery = py_trees.composites.Parallel(
        name=ID + "HandleLostParallel",
        policy=py_trees.common.ParallelPolicy.SuccessOnOne(),
    )
    recovery.add_children(
        [
            WaitForPerson(name=ID + "InterruptOnPersonFound", look_down=look_down),
            py_trees.decorators.Repeat(
                name=ID + "SearchLoop", child=patrol, num_success=-1
            ),
        ]
    )
    return recovery


def run_tree(create_root, tree_name, default_yaml, args=None, tick_period_ms=None):
    """
    Build, set up and spin one leading tree.

    `tick_period_ms` defaults to the constants file's `tick_period_ms`; passing
    one overrides it.
    """
    tree_runner.run_tree(
        create_root,
        tree_name,
        PACKAGE_NAME,
        NODE_NAME,
        default_yaml,
        args=args,
        tick_period_ms=tick_period_ms,
    )
