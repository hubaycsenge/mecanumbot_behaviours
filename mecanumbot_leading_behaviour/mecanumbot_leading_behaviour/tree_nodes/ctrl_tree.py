"""
Control (neutral) condition: commute the route, start to end and back (2026-12-02).

As specified by Csenge: once the person first appears on the camera
(`WaitForTrialStart`), the robot just drives the route defined by the
checkpoints from the start to its last checkpoint (`FollowRoute`, legs of up to
`route_lookahead` checkpoints, never stopped for anybody) and back to the
start (`ReturnAlongRoute`), over and over. It does not look for, approach,
address or thank the person, the LEDs stay in their start setting, and the head
stays where the trial start left it.

Until 2026-12-02 this condition greeted the person, led them along the route
with the dog tree's following check, went back for them when they were lost,
held still at the end and thanked them for the ball, with LED patterns for the
greeting and the thank-you.
"""

import sys

import py_trees

from mecanumbot_leading_behaviour.wifi import wifi_constants_filename
from mecanumbot_leading_behaviour.behaviours.blackboard_managers import (
    ConstantParamsToBlackboard,
    SetRouteCheckpoint,
)
from mecanumbot_leading_behaviour.behaviours.route_behaviours import (
    CheckRobotAtLastCheckpoint,
    FollowRoute,
    ReturnAlongRoute,
    TurnToward,
)
from mecanumbot_leading_behaviour.behaviours.start_gate import WaitForTrialStart
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    resolve_yaml_path,
    run_tree,
)
from mecanumbot_movement_behaviours.targets import CHECKPOINT
from mecanumbot_movement_behaviours.turning import SHORTEST

TREE_NAME = "ctrl_tree"
# With no --yaml_path, the file the Wi-Fi network selects (`wifi.py`).
DEFAULT_YAML_FILENAME = wifi_constants_filename()


def get_yaml_path():
    return resolve_yaml_path(TREE_NAME, DEFAULT_YAML_FILENAME)


def create_drive_to_end():
    """Drive legs of the route until the robot stands at its last checkpoint."""
    leg = py_trees.composites.Sequence(name="ForwardLeg", memory=True)
    leg.add_children(
        [
            TurnToward(
                name="TurnTowardCheckpointStep",
                target_type=CHECKPOINT,
                direction=SHORTEST,
                min_rotation_key="route_turn_min",
                head=None,
            ),
            FollowRoute(name="FollowRouteLeg", grace=float("inf"), paced=False),
            # Not at the end yet: fail, so the Retry drives the next leg.
            CheckRobotAtLastCheckpoint(name="AtLastCheckpoint"),
        ]
    )
    return py_trees.decorators.Retry(
        name="DriveToEnd", child=leg, num_failures=sys.maxsize
    )


def create_root(yaml_path=None):
    if yaml_path is None:
        yaml_path = get_yaml_path()

    commute = py_trees.composites.Sequence(name="Commute", memory=True)
    commute.add_children(
        [
            SetRouteCheckpoint(name="FromTheStart", index=0),
            create_drive_to_end(),
            ReturnAlongRoute(name="BackToStart"),
        ]
    )

    root = py_trees.composites.Sequence("ROOT", memory=True)
    root.add_children(
        [
            ConstantParamsToBlackboard(
                name="LoadConstantParams", yaml_path=yaml_path, scripts=()
            ),
            WaitForTrialStart(name="WaitForTrialStart"),
            py_trees.decorators.Repeat("CommuteLoop", commute, num_success=-1),
        ]
    )
    return root


def main(args=None):
    run_tree(create_root, TREE_NAME, DEFAULT_YAML_FILENAME, args=args)


if __name__ == "__main__":
    main()
