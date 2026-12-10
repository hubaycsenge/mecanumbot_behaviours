"""
LED leading behaviour (rewritten 2026-12-02, as specified by Csenge).

The robot commutes between the person and the stop along the same route as
the dog-inspired tree, and signals with its lights only. Its alerts and its
signals at the stop are LED patterns with **no movement element**: no wiggle,
no gesture, no look back. The head never moves either: there is no body gaze
in this condition, and it holds the fixed `neck_seek_pos` / `neck_level_pos`.

* **Start.** When the person first appears on the camera, walk up to them
  (stepped, to `robot_closeness_threshold`) and play `catch_attention` on all
  four panels.
* **Lead.** Drive the route to its last checkpoint -- the one before the
  target -- in legs of up to `route_lookahead` checkpoints, with the progress
  pattern running for the whole drive (`LEDLeadSignal`). Nothing is checked on
  the way: the robot does not stop for a trailing person.
* **At the stop**, first: is the person near (`Dog_following_max_threshold`)?
  - near: turn to them, blink the panels that point at the target
    (`LEDTargetDirection`), turn back to the target and play
    `indicate_target`; again on every pass while they stay near;
  - lost or too far: play `indicate_target` where it stands, without moving,
    and only then go back for them.
* **Going back** drives the route towards the first checkpoint with the lights
  dark (`ReturnAlongRoute`), watching for the person (`WaitForPerson`). The
  moment somebody is seen: one yellow blink (`recognition`), the drive is
  stopped, the robot walks up to them and plays `catch_attention`, and leads
  on to the stop again. Only if it gets back to the start without seeing
  anybody does it search with the shared patrol (`tree_common`).
* **The grabbers** are closed as soon as the constants are loaded and stay
  closed for the whole run (`HoldGrabbers`, `ball_grip_left` /
  `ball_grip_right`): the robot commutes with them closed, and a ball handed
  over is held, never dropped.
* **The ball**, whenever `has_object` turns true: turn to the person and play
  `thank` on the panels facing them.

What changed from the tree before 2026-12-02: the greeting turned to the
person before the lights; the drive was cut short and checked after every leg
(`DogCheckFollowing`); at the stop the target was signalled before the person
was checked, a far person was greeted where they stood, and the robot did not
go back along the route for them; there was no recognition blink; and the
body gaze tilted the head while the robot looked for the person.
"""

import py_trees

from mecanumbot_leading_behaviour.wifi import wifi_constants_filename
from mecanumbot_leading_behaviour.behaviours.LED_behaviours import (
    LEAD_KEYS,
    CheckSubjectNearRobot,
    HoldGrabbers,
    LEDBehaviourSequence,
    LEDLeadSignal,
    LEDTargetDirection,
    LevelHead,
)
from mecanumbot_leading_behaviour.behaviours.blackboard_managers import (
    LED_SCRIPTS,
    ConfiguredTimer,
    ConstantParamsToBlackboard,
)
from mecanumbot_leading_behaviour.behaviours.dog_behaviours import DogResumeLeading
from mecanumbot_leading_behaviour.behaviours.route_behaviours import (
    Approach,
    CheckRobotAtLastCheckpoint,
    CheckRobotHasBall,
    FindPeople,
    FollowRoute,
    ReturnAlongRoute,
    TurnToward,
    WaitForPerson,
)
from mecanumbot_leading_behaviour.behaviours.start_gate import WaitForTrialStart
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    create_recover_lost_sequence,
    resolve_yaml_path,
    run_tree,
)
from mecanumbot_movement_behaviours.targets import (
    CHECKPOINT,
    LAST_CHECKPOINT,
    SUBJECT,
    TARGET,
)
from mecanumbot_movement_behaviours.turning import SHORTEST

TREE_NAME = "LED_tree"
# With no --yaml_path, the file the Wi-Fi network selects (`wifi.py`).
DEFAULT_YAML_FILENAME = wifi_constants_filename()


def get_yaml_path():
    return resolve_yaml_path(TREE_NAME, DEFAULT_YAML_FILENAME)


def create_greet(ID):
    """Walk up to the person and play `catch_attention`: lights only, no turn to them."""
    greet = py_trees.composites.Sequence(name=ID + "Greet", memory=True)
    greet.add_children(
        [
            Approach(name=ID + "ApproachSubject", target_type=SUBJECT, mode="stepped"),
            LevelHead(name=ID + "ParkHead"),
            LEDBehaviourSequence(ID + "LCatch", "catch_attention"),
        ]
    )
    return greet


def create_thank():
    """Turn to whoever handed the ball over -- finding them first if need be -- and thank them."""
    face_giver = py_trees.composites.Selector(name="FaceBallGiver", memory=True)
    face_giver.add_children(
        [
            TurnToward(
                name="TurnTowardBallGiver",
                target_type=SUBJECT,
                head=None,
                direction=SHORTEST,
            ),
            FindPeople(name="FindPersonBallReaction", head=None),
        ]
    )
    thank = py_trees.composites.Sequence(name="BallReactionSeq", memory=True)
    thank.add_children(
        [
            CheckRobotHasBall(name="CheckIfHasBall"),
            face_giver,
            LevelHead(name="ParkHeadToThank"),
            LEDBehaviourSequence("LThank", "thank", addressed=True),
            ConfiguredTimer(name="ThankDelayTimer", key="thank_delay"),
        ]
    )
    return thank


def create_lead_leg():
    """Face the way the route goes if it really bends, then drive a leg with the lights on."""
    drive = FollowRoute(name="FollowRouteLeg", grace=float("inf"), paced=False)
    # The drive ends the parallel; the lights beside it never finish.
    driving = py_trees.composites.Parallel(
        name="LeadWithLights",
        policy=py_trees.common.ParallelPolicy.SuccessOnSelected(
            children=[drive], synchronise=False
        ),
    )
    driving.add_children(
        [LEDLeadSignal(name="LLead", target_type=LAST_CHECKPOINT), drive]
    )
    leg = py_trees.composites.Sequence(name="LeadLegSequence", memory=True)
    leg.add_children(
        [
            TurnToward(
                name="TurnTowardCheckpointStep",
                target_type=CHECKPOINT,
                direction=SHORTEST,
                min_rotation_key="route_turn_min",
                head=None,
            ),
            driving,
        ]
    )
    return leg


def create_go_back_and_retrieve():
    """
    Drive the route back towards the start until the person is seen, then fetch them.

    The drive runs beside `WaitForPerson`, which cancels it the moment anybody
    is seen -- at once, if they are already in view. Getting back to the start
    alone (or a way back nav2 cannot drive) fails the parallel, and only then
    does the shared patrol search for them.
    """
    drive_back = py_trees.composites.Sequence(name="DriveBackToStart", memory=True)
    drive_back.add_children(
        [
            ReturnAlongRoute(name="ReturnAlongRoute"),
            py_trees.behaviours.Failure(name="BackAtStartAlone"),
        ]
    )
    way_back = py_trees.composites.Parallel(
        name="WatchOnTheWayBack",
        policy=py_trees.common.ParallelPolicy.SuccessOnOne(),
    )
    way_back.add_children(
        [WaitForPerson(name="InterruptWayBackOnPerson", look_down=False), drive_back]
    )
    find = py_trees.composites.Selector(name="FindOnWayBackOrSearch", memory=True)
    find.add_children(
        [way_back, create_recover_lost_sequence(ID="Patrol", look_down=False)]
    )

    retrieve = py_trees.composites.Sequence(name="GoBackAndRetrieve", memory=True)
    retrieve.add_children(
        [
            find,
            LEDBehaviourSequence("LRecognition", "recognition"),
            create_greet(ID="Regain"),
            DogResumeLeading(name="ResumeLeadingCheckpoint"),
        ]
    )
    return retrieve


def create_stop():
    """One pass at the stop: point the target out to a near person, else go back for them."""
    point_out = py_trees.composites.Sequence(name="PointOutTarget", memory=True)
    point_out.add_children(
        [
            CheckSubjectNearRobot(name="CheckSubjectNearRobot"),
            TurnToward(
                name="TurnTowardSubjectAtStop",
                target_type=SUBJECT,
                head=None,
                direction=SHORTEST,
            ),
            LevelHead(name="ParkHeadToPoint"),
            LEDTargetDirection(name="LDirection", target_type=TARGET),
            TurnToward(
                name="TurnBackTowardTarget",
                target_type=TARGET,
                head=None,
                direction=SHORTEST,
            ),
            LEDBehaviourSequence("LShowTarget", "indicate_target"),
        ]
    )
    show_then_go_back = py_trees.composites.Sequence(name="ShowThenGoBack", memory=True)
    show_then_go_back.add_children(
        [
            LevelHead(name="ParkHeadToShow"),
            LEDBehaviourSequence("LShowInPlace", "indicate_target"),
            create_go_back_and_retrieve(),
        ]
    )
    at_stop = py_trees.composites.Selector(name="AtStopSelector", memory=True)
    at_stop.add_children([point_out, show_then_go_back])

    stop = py_trees.composites.Sequence(name="StopSeq", memory=True)
    stop.add_children([CheckRobotAtLastCheckpoint(name="CheckRobotAtStop"), at_stop])
    return stop


def create_opening():
    """Greet the person who started the trial; search the route first if they are gone."""
    search_then_greet = py_trees.composites.Sequence(name="SearchThenGreet", memory=True)
    search_then_greet.add_children(
        [
            create_recover_lost_sequence(ID="Init", look_down=False),
            create_greet(ID="Recov"),
        ]
    )
    opening = py_trees.composites.Selector("GreetOrFind", memory=True)
    opening.add_children([create_greet(ID="Init"), search_then_greet])
    return opening


def create_root(yaml_path=None):
    if yaml_path is None:
        yaml_path = get_yaml_path()

    cycle = py_trees.composites.Selector(name="StopOrLead", memory=True)
    cycle.add_children([create_stop(), create_lead_leg()])

    ball_or_lead = py_trees.composites.Selector("BallFirst", memory=False)
    ball_or_lead.add_children(
        [
            py_trees.decorators.Repeat(
                name="BallReactionRepeat", child=create_thank(), num_success=-1
            ),
            cycle,
        ]
    )

    root = py_trees.composites.Sequence("ROOT", memory=True)
    root.add_children(
        [
            ConstantParamsToBlackboard(
                name="LoadConstantParams",
                yaml_path=yaml_path,
                scripts=LED_SCRIPTS,
                required=tuple(LEAD_KEYS.values()),
            ),
            # Grabbers closed for the whole run, ball or no ball.
            HoldGrabbers(name="CloseGrabbers"),
            WaitForTrialStart(name="WaitForTrialStart"),
            create_opening(),
            DogResumeLeading(name="ResumeAfterFirstGreet"),
            py_trees.decorators.Repeat("LeadLoop", ball_or_lead, num_success=-1),
        ]
    )
    return root


def main(args=None):
    run_tree(create_root, TREE_NAME, DEFAULT_YAML_FILENAME, args=args)


if __name__ == "__main__":
    main()
