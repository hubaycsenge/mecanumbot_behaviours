"""
Control condition: the same route as the dog-inspired tree, with the least signalling.

Built by `route_condition.py`, shared with the LED condition; its docstring has
the whole loop. The robot greets the person when it finds them and thanks them
for the ball by turning to them and showing the LED pattern (`catch_attention`,
`thank`), as asked for on 2026-11-27. Nothing else is signalled: no lights
while it drives, nothing at the end of the route, where it holds still until
the ball is handed over, and no body gaze -- the head moves only to the
search tilt while it looks for the person and back to level once they are
found.

Until 2026-11-27 it drove to the start and then straight to the last
checkpoint with two nav2 goals, never along the route, and never looked for
the person once the trial had started.
"""

from mecanumbot_leading_behaviour.tree_nodes.route_condition import (
    CONTROL,
    create_route_condition_root,
)
from mecanumbot_leading_behaviour.tree_nodes.tree_common import (
    resolve_yaml_path,
    run_tree,
)

TREE_NAME = "ctrl_tree"
DEFAULT_YAML_FILENAME = "behaviour_setting_constants.yaml"


def get_yaml_path():
    return resolve_yaml_path(TREE_NAME, DEFAULT_YAML_FILENAME)


def create_root(yaml_path=None):
    if yaml_path is None:
        yaml_path = get_yaml_path()
    return create_route_condition_root(CONTROL, yaml_path)


def main(args=None):
    run_tree(create_root, TREE_NAME, DEFAULT_YAML_FILENAME, args=args)


if __name__ == "__main__":
    main()
