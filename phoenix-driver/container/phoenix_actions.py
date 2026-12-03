"""Resolve lance's launch presets as lance.launch.py does and write the
Phoenix driver actions they select to a JSON file. run.sh --canbus on macOS
runs the drivers in the Phoenix container from that file, so they get the
same settings as on Linux, and runs the rest of the launch natively.

usage: phoenix_actions.py OUTPUT_JSON [KEY:=VALUE ...]

The KEY:=VALUE arguments are the launch arguments given to run.sh. Prints the
names of the Phoenix actions found, one per line. Exit status 0 if there is
at least one, 3 if there are none (OUTPUT_JSON is then not written).

Needs the workspace's ROS environment (install/setup.bash) for launch_utils
and the lance package's config.
"""
import contextlib
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory

sys.path.append(os.path.join(get_package_share_directory('launch_utils'), 'src'))
from launch_utils.common import parse_launch_args, try_load_json_from_args  # noqa: E402
from launch_utils.preprocess import preprocess_launch_json  # noqa: E402

# The actions phoenix_launch_utils.get_phoenix_actions starts
PHOENIX_ACTIONS = ('lance1_phx5_driver', 'lance1_phx6_driver', 'phx6_driver')
NO_PHOENIX_ACTIONS = 3


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    output_path = sys.argv[1]
    launch_args = parse_launch_args(sys.argv[2:])
    default_path = os.path.join(
        get_package_share_directory('lance'), 'config', 'launch.json')
    # the preprocessor reports each action it configures on stdout
    with contextlib.redirect_stdout(sys.stderr if os.environ.get('PHOENIX_ACTIONS_DEBUG')
                                    else open(os.devnull, 'w')):
        config = preprocess_launch_json(
            try_load_json_from_args(launch_args, default_path), launch_args)
    actions = {name: config[name] for name in PHOENIX_ACTIONS if name in config}
    if not actions:
        return NO_PHOENIX_ACTIONS
    # Without the preprocessor marker phoenix.launch.py uses the actions as
    # they are and starts nothing else
    with open(output_path, 'w') as output:
        json.dump(actions, output, indent=2)
    for name in actions:
        print(name)
    return 0


if __name__ == '__main__':
    sys.exit(main())
