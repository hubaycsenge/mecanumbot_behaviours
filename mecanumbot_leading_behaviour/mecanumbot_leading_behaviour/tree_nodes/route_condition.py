"""
The route as the LED and Control conditions lead it.

Both conditions walk the same route as the dog-inspired tree, checkpoint by
checkpoint, in legs (`FollowRoute`), and differ from it, and from each other,
only in what they signal. Until 2026-11-27 neither did: the LED tree sent nav2
one goal straight to the last checkpoint, and the Control tree one to the start
and one to the end, so the two non-dog conditions took the shortest path
through the room rather than the route the Doglike condition leads along.

One cycle of the loop (2026-11-27, as specified by Csenge):

* **Lead a leg** of the route. No look back: that turn is the dog-inspired
  condition's manipulation. The leg is still cut short when the human stops
  following (`FollowRoute`, `check_in_grace`), so the robot keeps watching for
  them from the fusion's track the whole way.
* **Check they are still following** (`DogCheckFollowing`): within
  `Dog_following_max_threshold`, and not out of sight for more than
  `Dog_max_wander_allowed` checks in a row. If not, they are lost.
* **Lost: back down the route** (`ReturnAlongRoute`, 2026-11-27). No look back
  and no turn on the spot: the robot drives the route the other way, from
  wherever it lost them -- the end of the route included -- to the start,
  watching the whole way (`WaitForPerson`). The moment somebody is seen the
  drive is cancelled, and the robot walks up to them, turns to them and greets
  them. Only if it gets back to the start without seeing anybody does it
  search, with the shared patrol (`tree_common`: full turns, the last sighting
  first, the route back and forth). Either way leading then resumes towards
  the same end of the route (`DogResumeLeading`), never towards a new one.
  Until 2026-11-27 losing the human went straight into that patrol, whose
  opening full turn on the spot was the look back this condition must not
  have.
* **At the end of the route** the LED condition shows the target as it did
  before (turn to it, `indicate_target`, point it out to a near person or go
  and ask a far one for attention, show it again, and repeat while they are
  near it). The Control condition holds still there.
* **The ball comes first, always.** The selector at the top of the loop has no
  memory, so the moment `has_object` turns true whatever is running is
  stopped, and the robot turns to the person and thanks them.

What the conditions signal:

| | LED | Control |
|---|---|---|
| greeting | turn to them, `catch_attention` on the LEDs | the same |
| while driving | `LEDLeadSignal` on all four panels | dark |
| at the end of the route | the target signalling above | nothing |
| the ball | turn to them, `thank` on the panels facing them | the same |

The Control condition's greeting and thank-you were asked for as "turn toward
+ LED patterns after" (2026-11-27). Until then it had no signalling at all.
"""

import py_trees

from mecanumbot_leading_behaviour.behaviours.LED_behaviours import (
    LEAD_KEYS,
    CheckSubjectNearRobot,
    LEDBehaviourSequence,
    LEDLeadSignal,
    LEDTargetDirection,
    LevelHead,
    ResetLeadPacing,
)
from mecanumbot_leading_behaviour.behaviours.blackboard_managers import (
    LED_SCRIPTS,
    ConfiguredTimer,
    ConstantParamsToBlackboard,
)
from mecanumbot_leading_behaviour.behaviours.defaults import file_constant
from mecanumbot_leading_behaviour.behaviours.dog_behaviours import (
    DogCheckFollowing,
    DogResumeLeading,
)
from mecanumbot_leading_behaviour.behaviours.route_behaviours import (
    Approach,
    CheckRobotAtLastCheckpoint,
    CheckRobotHasBall,
    CheckSubjectTargetSuccess,
    FindPeople,
    FollowRoute,
    ReturnAlongRoute,
    TurnToward,
    WaitForPerson,
)
from mecanumbot_leading_behaviour.behaviours.start_gate import WaitForTrialStart
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    build_params,
    create_recover_lost_sequence,
)
from mecanumbot_movement_behaviours.defaults import start_body_gaze
from mecanumbot_movement_behaviours.targets import (
    CHECKPOINT,
    LAST_CHECKPOINT,
    SUBJECT,
    TARGET,
)
from mecanumbot_movement_behaviours.turning import SHORTEST

LED = "LED"
CONTROL = "Control"
CONDITIONS = (LED, CONTROL)


def create_greet(ID):
    """
    Walk up to the human, turn to them and show `catch_attention`.

    Stepped, as in the dog-inspired tree, so the robot ends within
    `robot_closeness_threshold` of them rather than greeting them from across
    the room. The head is parked level before the lights, as the LED tree has
    always done once the person is found and faced.
    """
    greet = py_trees.composites.Sequence(name=ID + "Greet", memory=True)
    greet.add_children(
        [
            Approach(name=ID + "ApproachSubject", target_type=SUBJECT, mode="stepped"),
            TurnToward(name=ID + "TurnTowardSubject", target_type=SUBJECT, head=None),
            LevelHead(name=ID + "ParkHead"),
            LEDBehaviourSequence(ID + "LCatch", "catch_attention"),
        ]
    )
    return greet


def create_thank():
    """Turn to whoever handed the ball over -- finding them first if need be -- and thank them."""
    # Turn straight to where the person was last seen; only if nobody has been
    # seen does the robot spin to find somebody (2026-10-21, LED tree).
    face_giver = py_trees.composites.Selector(name="FaceBallGiver", memory=True)
    face_giver.add_children(
        [
            TurnToward(
                name="TurnTowardBallGiver",
                target_type=SUBJECT,
                head=None,
                direction=SHORTEST,
            ),
            FindPeople(name="FindPersonBallReaction"),
        ]
    )
    thank = py_trees.composites.Sequence(name="BallReactionSeq", memory=True)
    thank.add_children(
        [
            CheckRobotHasBall(name="CheckIfHasBall"),
            face_giver,
            LevelHead(name="ParkHeadToThank"),
            LEDBehaviourSequence("LThank", "thank", addressed=True),
            # Paces the thank-you while the robot holds on to the ball.
            ConfiguredTimer(name="ThankDelayTimer", key="thank_delay"),
        ]
    )
    return thank


def create_lead_leg(condition):
    """Face the way the route goes if it really bends, then drive one leg."""
    drive = FollowRoute(name="FollowRouteLeg")
    if condition == LED:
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
    else:
        driving = drive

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


def create_led_show_target():
    """
    Build the LED condition's signalling at the end of the route, as it was before.

    Its last step repeats while the human stays near the target and fails when
    they are not, which ends the lead cycle and sends the robot to find them.
    """
    show_while_close = py_trees.composites.Sequence(
        name="ShowWhileSubjectClose", memory=True
    )
    show_while_close.add_children(
        [
            FindPeople(name="FindPersonClose"),
            CheckSubjectTargetSuccess(name="CheckSubjectNearTarget"),
            LevelHead(name="ParkHeadToPointClose"),
            LEDTargetDirection(name="LDirectionClose", target_type=TARGET),
            TurnToward(name="TurnTowardTarget", target_type=TARGET, head=None),
            LEDBehaviourSequence("LNear", "indicate_close_target"),
        ]
    )

    # Near: turn to them and point at the target with the lights.
    point_out = py_trees.composites.Sequence(name="PointOutTarget", memory=True)
    point_out.add_children(
        [
            CheckSubjectNearRobot(name="CheckSubjectNearRobot"),
            TurnToward(name="TurnTowardSubjectAtEnd", target_type=SUBJECT, head=None),
            LevelHead(name="ParkHeadToPoint"),
            LEDTargetDirection(name="LDirection", target_type=TARGET),
        ]
    )
    # Far, or not in view: go to them and ask for attention. Somebody nowhere
    # in view fails this, and the cycle's failure is what starts the patrol.
    address_person = py_trees.composites.Selector("AddressPersonAtEnd", memory=True)
    address_person.add_children([point_out, create_greet(ID="End")])

    show = py_trees.composites.Sequence(name="ShowAtEndSeq", memory=True)
    show.add_children(
        [
            CheckRobotAtLastCheckpoint(name="CheckRobotAtRouteEnd"),
            TurnToward(
                name="TurnTowardTargetAtEnd",
                target_type=TARGET,
                head=None,
                direction=SHORTEST,
            ),
            LEDBehaviourSequence("LShow", "indicate_target"),
            address_person,
            TurnToward(
                name="TurnBackTowardTarget",
                target_type=TARGET,
                head=None,
                direction=SHORTEST,
            ),
            LEDBehaviourSequence("LShowAgain", "indicate_target"),
            py_trees.decorators.Repeat(
                name="ShowWhileCloseLoop", child=show_while_close, num_success=-1
            ),
        ]
    )
    return show


def create_control_wait_at_end():
    """Build the Control condition at the end of the route: stand there until the ball."""
    wait = py_trees.composites.Sequence(name="WaitAtEndSeq", memory=True)
    wait.add_children(
        [
            CheckRobotAtLastCheckpoint(name="CheckRobotAtRouteEnd"),
            py_trees.behaviours.Running(name="HoldAtRouteEnd"),
        ]
    )
    return wait


def create_find_on_way_back():
    """
    Look for a lost human by walking the route back to the start, then searching.

    The drive back runs beside `WaitForPerson`: the moment anybody is seen it
    is cancelled and this succeeds, and the tree goes on to walk up to them and
    greet them. Getting back to the start alone fails the parallel (so does a
    way back nav2 cannot drive), and only then does the robot search for them
    with the shared patrol -- full turns and all.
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
        [
            WaitForPerson(name="InterruptWayBackOnPerson", look_down=False),
            drive_back,
        ]
    )
    find = py_trees.composites.Selector(name="FindOnWayBackOrSearch", memory=True)
    find.add_children(
        [way_back, create_recover_lost_sequence(ID="Patrol", look_down=False)]
    )
    return find


def create_route_condition_root(condition, yaml_path):
    """Build the LED or Control tree around the route; see the module docstring."""
    if condition not in CONDITIONS:
        raise ValueError(f"unknown condition '{condition}', expected one of {CONDITIONS}")
    led = condition == LED
    params = build_params(yaml_path)

    # --- reach the human at the start: directly, or search the route first ---
    recover_then_greet = py_trees.composites.Sequence(
        name="RecoverThenGreet", memory=True
    )
    recover_then_greet.add_children(
        [
            create_recover_lost_sequence(ID="Init", look_down=False),
            create_greet(ID="Recov"),
        ]
    )
    greet_or_find = py_trees.composites.Selector("GreetOrFind", memory=True)
    greet_or_find.add_children([create_greet(ID="Init"), recover_then_greet])

    # --- one cycle: lead a leg (or signal at the end), then check -------------
    end_of_route = create_led_show_target() if led else create_control_wait_at_end()
    show_or_lead = py_trees.composites.Selector("ShowOrLeadStepSelector", memory=True)
    show_or_lead.add_children([end_of_route, create_lead_leg(condition)])

    still_following = py_trees.composites.Sequence(name="StillFollowingSeq", memory=True)
    still_following.add_children(
        [
            DogCheckFollowing(name="CheckFollowing"),
            # Without a look back nothing else restarts the leg budget, and
            # every leg after the first would be one checkpoint long.
            ResetLeadPacing(name="ResetLeadPacing"),
        ]
    )

    lead_cycle = py_trees.composites.Sequence(name="LeadCycleSequence", memory=True)
    lead_cycle.add_children([show_or_lead, still_following])

    # --- lost: back down the route, search at the start, greet, lead on -----
    recover_and_resume = py_trees.composites.Sequence(
        name="RecoverAndResumeSeq", memory=True
    )
    recover_and_resume.add_children(
        [
            create_find_on_way_back(),
            create_greet(ID="Regain"),
            DogResumeLeading(name="ResumeLeadingCheckpoint"),
        ]
    )
    lead_or_recover = py_trees.composites.Selector("LeadOrRecoverSelector", memory=True)
    lead_or_recover.add_children(
        [
            lead_cycle,
            py_trees.decorators.Retry(
                name="RecoverAndResumeRetry",
                child=recover_and_resume,
                num_failures=int(file_constant(params, "recover_retries")),
            ),
        ]
    )

    # --- the ball first, on every tick ---------------------------------------
    ball_or_lead = py_trees.composites.Selector("BallFirst", memory=False)
    ball_or_lead.add_children(
        [
            py_trees.decorators.Repeat(
                name="BallReactionRepeat", child=create_thank(), num_success=-1
            ),
            lead_or_recover,
        ]
    )

    root = py_trees.composites.Sequence("ROOT", memory=True)
    root.add_children(
        [
            ConstantParamsToBlackboard(
                name="LoadConstantParams",
                yaml_path=yaml_path,
                scripts=LED_SCRIPTS,
                required=tuple(LEAD_KEYS.values()) if led else (),
                # The control tree has no body gaze: its head moves only to
                # the search tilt and back to level.
                on_loaded=(start_body_gaze,) if led else (),
            ),
            # Hold still, head at person height, until somebody is on camera.
            WaitForTrialStart(name="WaitForTrialStart"),
            greet_or_find,
            # Lead on from where the greeting left the pair, towards the end.
            DogResumeLeading(name="ResumeAfterFirstGreet"),
            py_trees.decorators.Repeat("LeadLoop", ball_or_lead, num_success=-1),
        ]
    )
    return root
