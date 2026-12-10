"""
Dog-inspired leading behaviour (rewritten 2026-12-02, as specified by Csenge).

The robot leads a human from checkpoint to checkpoint the way a dog leads a
person, and looks back for them at every checkpoint.

* **Start.** When the person first appears on the camera (`WaitForTrialStart`)
  the robot, standing at the first checkpoint, walks up to them and alerts
  them (turn to them, attention wiggle, `catch_attention` gesture), then leads
  on to the next checkpoint (`DogResumeLeading`).
* **At every checkpoint: the look back.** A slow full turn (`GlanceBack`) that
  stops on the first person it sees and turns onto them. During that turn --
  and otherwise only in the ball reaction below -- the head follows the body
  gaze, which frames where an adult's head should be (1.5-2.0 m tall people: the `standing` band in
  `body_profiles`) at the range the LiDAR gives, and with nobody person-like in
  view, the head of somebody standing just behind the nearest thing in front of
  the camera, so a person behind a screen is looked for over its top
  (`body_gaze.py`, `body_gaze_occluder_*`). Everywhere else the head holds the
  fixed `neck_seek_pos` / `neck_level_pos`, or is moved by a gesture script.
  It does not nod onto low faces (`look_down=False`).

  - found, and within `Dog_following_max_threshold`: lead on to the next
    checkpoint, and look back again there;
  - found, but further: walk up to them (stepped, to
    `robot_closeness_threshold`), alert them, and lead on to the nearest
    checkpoint ahead of the pair;
  - not found: **patrol**.
* **The patrol.** From the checkpoint it stands on, the robot drives to the
  next checkpoint in the direction the person was last seen (back down the
  route if they were behind, on if ahead), looks back there with the same turn
  and head, and keeps stepping that way; at the end of the route it turns
  round and searches the other way. `WaitForPerson` runs beside it, so the
  moment anybody is seen -- mid-turn or mid-drive -- the search stops. Then:
  walk up to them if they are further than `Dog_following_max_threshold`,
  alert them, and lead on to the nearest checkpoint ahead.
* **At the stop** (the last route checkpoint), every pass of the loop:
  - the person is near: turn to the target, show it (`indicate_target`), wait
    `show_turn_delay`, turn to the person and alert them -- again and again
    while they stay near and the ball has not been handed over;
  - the person is not near: look back for them, and walk up to and alert them
    if they are found;
  - nobody is found: the patrol, then back to the stop.
* **The ball.** The moment `has_object` turns true, wherever the robot is in
  the loop: close the grabbers on it and keep them closed for the rest of the
  run (every later gesture and head move included), then turn to the person --
  look back for them if nobody is in view, patrol if the look back finds
  nobody -- walk up to them if they are too far, face them, and thank them
  with a nod played about the tilt the body gaze has aimed at their head. The
  head is the gaze's throughout. Until the thank-you is made the robot keeps
  trying; it does not go back to leading with the ball.

What changed from the tree before 2026-12-02: the look back was paced
(`DogCheckInDue`: every checkpoint, every 20 s, or when the human went quiet)
and a leg could be cut short mid-route; the trailing human was waited for
(`DogWaitForCatchUp`); the patrol scanned with `Spin360`, drove to the last
sighting first and nodded onto low faces; at the stop the robot faced the
person before the target; and the body gaze steered the head whenever it was
lifted -- through every approach, turn and wait -- framing the whole body.
"""

import py_trees

from mecanumbot_leading_behaviour.wifi import wifi_constants_filename
from mecanumbot_leading_behaviour.behaviours.LED_behaviours import (
    CheckSubjectNearRobot,
    HoldGrabbers,
)
from mecanumbot_leading_behaviour.behaviours.blackboard_managers import (
    GESTURE_SCRIPTS,
    ConfiguredTimer,
    ConstantParamsToBlackboard,
)
from mecanumbot_leading_behaviour.behaviours.dog_behaviours import (
    DogAimHead,
    DogBehaviourSequence,
    DogResumeLeading,
)
from mecanumbot_leading_behaviour.behaviours.route_behaviours import (
    Approach,
    CheckRobotAtLastCheckpoint,
    CheckRobotHasBall,
    FollowRoute,
    GlanceBack,
    ManageSearchCheckpoint,
    RelativeTurnPattern,
    TurnToward,
    WaitForPerson,
)
from mecanumbot_leading_behaviour.behaviours.start_gate import WaitForTrialStart
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    resolve_yaml_path,
    run_tree,
)
from mecanumbot_movement_behaviours.defaults import start_body_gaze
from mecanumbot_movement_behaviours.ros_interfaces import HEAD_GAZE, BodyGaze
from mecanumbot_movement_behaviours.targets import CHECKPOINT, PATROL, SUBJECT, TARGET
from mecanumbot_movement_behaviours.turning import SHORTEST

TREE_NAME = "dog_tree"
# With no --yaml_path, the file the Wi-Fi network selects (`wifi.py`).
DEFAULT_YAML_FILENAME = wifi_constants_filename()

# A leg is never cut short for a trailing human: the look back is made at the
# checkpoint, not wherever the robot happened to notice.
NO_GRACE = float("inf")


def get_yaml_path():
    return resolve_yaml_path(TREE_NAME, DEFAULT_YAML_FILENAME)


def gaze_only_in_look_backs(node, blackboard, values):
    """Load hook: the gaze moves the head only in `HEAD_GAZE`, i.e. in a look back."""
    BodyGaze.steer_only(HEAD_GAZE)
    node.get_logger().info("Body gaze: steering the head only while looking back")


def create_look_back(ID):
    """Turn round until a person is seen, head at the expected head height."""
    return GlanceBack(name=ID + "LookBack", head=HEAD_GAZE, look_down=False)


def create_alert(ID):
    """Turn to the person, wiggle, and play the `catch_attention` gesture."""
    alert = py_trees.composites.Sequence(name=ID + "Alert", memory=True)
    alert.add_children(
        [
            TurnToward(name=ID + "TurnTowardSubject", target_type=SUBJECT),
            RelativeTurnPattern(name=ID + "AttentionTurnPattern"),
            DogBehaviourSequence(ID + "CatchAttention", "catch_attention"),
        ]
    )
    return alert


def create_get_near(ID):
    """SUCCESS once the person is near: at once if they are, else after walking up to them."""
    near = py_trees.composites.Selector(name=ID + "NearOrApproach", memory=True)
    near.add_children(
        [
            CheckSubjectNearRobot(name=ID + "SubjectNear"),
            Approach(name=ID + "ApproachSubject", target_type=SUBJECT, mode="stepped"),
        ]
    )
    return near


def create_reach_and_alert(ID):
    """Walk up to the person if they are far, then alert them."""
    seq = py_trees.composites.Sequence(name=ID + "ReachAndAlert", memory=True)
    seq.add_children([create_get_near(ID), create_alert(ID)])
    return seq


def create_patrol(ID):
    """
    Search the route checkpoint by checkpoint, looking back at each; stop on a person.

    The first stop is one checkpoint from the one the robot stands on, in the
    direction the person was last seen (`step_first`); the search turns round
    at either end of the route. Neither a drive nav2 cannot make nor a look
    back that finds nobody ends the search: it goes on to the next checkpoint.
    """
    step = py_trees.composites.Sequence(name=ID + "PatrolStep", memory=True)
    step.add_children(
        [
            ManageSearchCheckpoint(
                name=ID + "NextSearchCheckpoint",
                visit_last_seen=False,
                step_first=True,
            ),
            py_trees.decorators.FailureIsSuccess(
                name=ID + "TryDrive",
                child=Approach(name=ID + "GoToSearchCheckpoint", target_type=PATROL),
            ),
            py_trees.decorators.FailureIsSuccess(
                name=ID + "TryLookBack", child=create_look_back(ID + "Patrol")
            ),
        ]
    )
    patrol = py_trees.composites.Parallel(
        name=ID + "Patrol",
        policy=py_trees.common.ParallelPolicy.SuccessOnOne(),
    )
    patrol.add_children(
        [
            WaitForPerson(name=ID + "StopOnPerson", look_down=False),
            py_trees.decorators.Repeat(
                name=ID + "PatrolLoop", child=step, num_success=-1
            ),
        ]
    )
    return patrol


def create_patrol_and_regain(ID):
    """Patrol until somebody is seen, reach and alert them, pick the checkpoint to lead to."""
    seq = py_trees.composites.Sequence(name=ID + "PatrolAndRegain", memory=True)
    seq.add_children(
        [
            create_patrol(ID),
            create_reach_and_alert(ID + "Regain"),
            DogResumeLeading(name=ID + "ResumeLeading"),
        ]
    )
    return seq


def create_check_at_checkpoint():
    """
    Look back at a checkpoint, and act on what the look back found.

    Found and near: SUCCESS, lead on. Found and far: reach, alert, resume.
    Not found (or lost again on the way to them): the patrol.
    """
    found_far = py_trees.composites.Sequence(name="FoundFarSeq", memory=True)
    found_far.add_children(
        [
            create_reach_and_alert("Far"),
            DogResumeLeading(name="ResumeAfterReach"),
        ]
    )
    near_or_reach = py_trees.composites.Selector(name="NearOrReach", memory=True)
    near_or_reach.add_children(
        [CheckSubjectNearRobot(name="FoundNear"), found_far]
    )
    found = py_trees.composites.Sequence(name="LookBackSeq", memory=True)
    found.add_children([create_look_back("Checkpoint"), near_or_reach])

    check = py_trees.composites.Selector(name="CheckAtCheckpoint", memory=True)
    check.add_children([found, create_patrol_and_regain("Lost")])
    return check


def create_lead_leg():
    """Face the next checkpoint if the route bends, drive to it, and look back there."""
    after_leg = py_trees.composites.Selector(name="AtStopOrCheck", memory=True)
    after_leg.add_children(
        [
            # The stop has its own way of finding the person.
            CheckRobotAtLastCheckpoint(name="ArrivedAtStop"),
            create_check_at_checkpoint(),
        ]
    )
    leg = py_trees.composites.Sequence(name="LeadLegSequence", memory=True)
    leg.add_children(
        [
            TurnToward(
                name="TurnTowardCheckpointStep",
                target_type=CHECKPOINT,
                direction=SHORTEST,
                min_rotation_key="route_turn_min",
            ),
            FollowRoute(name="FollowRouteLeg", grace=NO_GRACE),
            after_leg,
        ]
    )
    return leg


def create_stop():
    """
    One pass at the stop: show the target to a near person, else go and get them.

    Played again on every pass of the loop, which is the target-person
    alternation of dog showing, for as long as the person stays near and the
    ball has not been given.
    """
    show = py_trees.composites.Sequence(name="ShowTargetSeq", memory=True)
    show.add_children(
        [
            CheckSubjectNearRobot(name="ShowSubjectNear"),
            TurnToward(name="TurnTowardTargetShow", target_type=TARGET, direction=SHORTEST),
            DogBehaviourSequence("DogShowTarget", "indicate_target"),
            ConfiguredTimer(name="TurnDelayTimer", key="show_turn_delay"),
            create_alert("Show"),
        ]
    )
    retrieve = py_trees.composites.Sequence(name="RetrieveSeq", memory=True)
    retrieve.add_children(
        [create_look_back("Stop"), create_reach_and_alert("Retrieve")]
    )
    at_stop = py_trees.composites.Selector(name="AtStopSelector", memory=True)
    at_stop.add_children([show, retrieve, create_patrol_and_regain("StopLost")])

    stop = py_trees.composites.Sequence(name="StopSeq", memory=True)
    stop.add_children([CheckRobotAtLastCheckpoint(name="CheckRobotAtStop"), at_stop])
    return stop


def create_ball_reaction():
    """
    Hold the ball, find the person who gave it, face them, and thank them.

    The grabbers close on the ball first and stay closed (`HoldGrabbers`). The
    person is found the cheapest way that works -- turn to them if they are
    tracked, else look back, else the patrol -- and walked up to if far. The
    head is the body gaze's throughout (`HEAD_GAZE`): framing where their head
    should be at the range the LiDAR gives, as in the look backs. The nod is
    played about the tilt the gaze settles on, so it is aimed at them.

    While the ball is held nothing else runs: a step that fails (the person
    lost again on the way to them) starts the search over rather than handing
    the robot back to leading.
    """
    find = py_trees.composites.Selector(name="FindBallGiver", memory=True)
    find.add_children(
        [
            TurnToward(
                name="TurnTowardBallGiver",
                target_type=SUBJECT,
                direction=SHORTEST,
                head=HEAD_GAZE,
            ),
            create_look_back("Ball"),
            create_patrol("Ball"),
        ]
    )
    near = py_trees.composites.Selector(name="BallNearOrApproach", memory=True)
    near.add_children(
        [
            CheckSubjectNearRobot(name="BallSubjectNear"),
            Approach(
                name="BallApproachSubject",
                target_type=SUBJECT,
                mode="stepped",
                head=HEAD_GAZE,
            ),
        ]
    )
    react = py_trees.composites.Sequence(name="BallReactionSteps", memory=True)
    react.add_children(
        [
            HoldGrabbers(name="HoldBall"),
            find,
            near,
            TurnToward(name="TurnTowardThanked", target_type=SUBJECT, head=HEAD_GAZE),
            DogAimHead(name="AimHeadToThank"),
            DogBehaviourSequence("DogThank", "thank", neck_from_head=True),
            ConfiguredTimer(name="ThankDelayTimer", key="thank_delay"),
        ]
    )
    # memory=False: the ball is checked on every tick, so the reaction stops if
    # it is taken out of the grabbers.
    thank = py_trees.composites.Sequence(name="BallReactionSeq", memory=False)
    thank.add_children(
        [
            CheckRobotHasBall(name="CheckIfBallGiven"),
            py_trees.decorators.FailureIsRunning(name="KeepTryingToThank", child=react),
        ]
    )
    return thank


def create_opening():
    """Reach the person who started the trial and alert them; search if they are gone."""
    direct = py_trees.composites.Sequence(name="OpeningDirect", memory=True)
    direct.add_children(
        [
            Approach(name="InitApproachSubject", target_type=SUBJECT, mode="stepped"),
            create_alert("Init"),
        ]
    )
    look = py_trees.composites.Sequence(name="OpeningLookBack", memory=True)
    look.add_children([create_look_back("Init"), create_reach_and_alert("InitFound")])

    found_on_patrol = py_trees.composites.Sequence(name="OpeningPatrol", memory=True)
    found_on_patrol.add_children(
        [create_patrol("Init"), create_reach_and_alert("InitPatrol")]
    )

    opening = py_trees.composites.Selector(name="Opening", memory=True)
    opening.add_children([direct, look, found_on_patrol])
    return opening


def create_root(yaml_path=None):
    if yaml_path is None:
        yaml_path = get_yaml_path()

    cycle = py_trees.composites.Selector(name="StopOrLead", memory=True)
    cycle.add_children([create_stop(), create_lead_leg()])

    # The ball is checked on every tick, so it pre-empts whatever is running.
    ball_or_lead = py_trees.composites.Selector("BallFirst", memory=False)
    ball_or_lead.add_children(
        [
            py_trees.decorators.Repeat(
                name="BallReactionRepeat", child=create_ball_reaction(), num_success=-1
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
                scripts=GESTURE_SCRIPTS,
                on_loaded=(start_body_gaze, gaze_only_in_look_backs),
            ),
            WaitForTrialStart(name="WaitForTrialStart"),
            create_opening(),
            DogResumeLeading(name="ResumeAfterOpening"),
            py_trees.decorators.Repeat("LeadLoop", ball_or_lead, num_success=-1),
        ]
    )
    return root


def main(args=None):
    run_tree(create_root, TREE_NAME, DEFAULT_YAML_FILENAME, args=args)


if __name__ == "__main__":
    main()
