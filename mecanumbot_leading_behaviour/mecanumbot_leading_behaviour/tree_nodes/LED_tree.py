"""
LED leading behaviour: the same route as the dog-inspired tree, signalled with lights.

This is the non-animal comparison condition, so the robot never gestures with
its head: there is no look back, no alternation, no gesture script. The tree is
built by `route_condition.py`, shared with the Control condition; its docstring
has the whole loop. What is particular to this condition:

* The lights are on for the whole drive: they flow the way the robot is going
  and fill with a second colour as it gets towards the end of the route
  (`LEDLeadSignal`). Greeting the person uses all four panels; the thank-you
  for the ball is shown on the half of the robot that faces them.
* At the end of the route the robot turns to the target and plays the green
  `indicate_target` signal. Somebody within `Dog_following_max_threshold` of
  the robot is turned to and shown the target with the panels that point at it
  in yellow (`LEDTargetDirection`); somebody further off is walked up to and
  greeted. Then the target is shown again, and again while they stay near it.
* The head moves only while the robot is looking for the person, where the
  body gaze (started as a load hook) tilts it to the height of the body the
  LiDAR expects. It does not nod (`look_down=False`), and it is parked level
  (`LevelHead`) once the person is found and faced, before any signal.
  `body_gaze_enabled: false` in the constants file gives the fixed head back.

Until 2026-11-27 this tree did not walk the route at all: it sent nav2 one goal
straight to the last checkpoint (the 09:22 LED run of that day drove from the
start to (-1.20, 2.60) by the shortest path), and it never checked whether the
person was still coming.
"""

from mecanumbot_leading_behaviour.tree_nodes.route_condition import (
    LED,
    create_route_condition_root,
)
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    resolve_yaml_path,
    run_tree,
)

TREE_NAME = "LED_tree"
DEFAULT_YAML_FILENAME = "Eto_behaviour_setting_constants.yaml"


def get_yaml_path():
    return resolve_yaml_path(TREE_NAME, DEFAULT_YAML_FILENAME)


def create_root(yaml_path=None):
    if yaml_path is None:
        yaml_path = get_yaml_path()
    return create_route_condition_root(LED, yaml_path)


def main(args=None):
    run_tree(create_root, TREE_NAME, DEFAULT_YAML_FILENAME, args=args)


if __name__ == "__main__":
    main()
