import os
import sys
# import glob

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, OpaqueFunction, Shutdown

sys.path.append(os.path.join(
    get_package_share_directory('launch_utils'), 'src'))
sys.path.append(os.path.join(
    get_package_share_directory('phoenix_ros_driver'), 'launch'))
from launch_utils.preprocess import preprocess_launch_json
from launch_utils.actions import NodeAction, get_util_actions
from launch_utils.common import try_load_json_from_args, parse_launch_args, get_local_ips, get_matched_local_ip
from phoenix_launch_utils import get_phoenix_actions

try:
    sys.path.append(os.path.join(
        get_package_share_directory('cardinal_perception'), 'launch'))
    from perception_launch_utils import get_perception_actions
    HAVE_PERCEPTION_UTILS = True
except Exception as e:
    HAVE_PERCEPTION_UTILS = False

try:
    sys.path.append(os.path.join(
        get_package_share_directory('csm_sim'), 'launch'))
    from sim_launch_utils import get_sim_actions
    HAVE_SIM_UTILS = True
except Exception as e:
    HAVE_SIM_UTILS = False

PKG_PATH = get_package_share_directory('lance')
DEFAULT_JSON_PATH = os.path.join(PKG_PATH, 'config', 'launch.json')


# def find_arduino():
#     matches = glob.glob("/dev/serial/by-id/*Arduino*")
#     if not matches:
#         return None
#     return matches[0]


def get_multiscan_driver_action(config):
    if 'driver_hostname' not in config and 'lidar_hostname' in config:
        config['driver_hostname'] = get_matched_local_ip(
            get_local_ips(),
            config['lidar_hostname'])
    return NodeAction(config).format_node(
        package='multiscan_driver',
        executable='multiscan_driver',
        output='screen'
    )

# def get_phx5_action(config):
#     return NodeAction(config).format_node(
#         package = 'phoenix_ros_driver',
#         executable = 'phx5_driver',
#         output = 'screen'
#     )

# def get_phx6_action(config):
#     arduino_device = find_arduino()
#     print(f'ARDUINO DEVICE IS {arduino_device}')
#     if arduino_device:
#         config['arduino_device'] = arduino_device
#     return NodeAction(config).format_node(
#         package = 'phoenix_ros_driver',
#         executable = 'phx6_driver',
#         output = 'screen'
#     )

def get_hopper_fullness_action(config):
    return NodeAction(config).format_node(
        package='lance',
        executable='hopper_fullness.py',
        output='screen'
    )

def get_redux_action(config):
    target = config.pop("target", None)
    if target == "robot":
        return NodeAction(config).format_node(
            package='net_adapter',
            executable='robot_endpoint',
            output='screen'
        )
    elif target == "client":
        return NodeAction(config).format_node(
            package='net_adapter',
            executable='client_endpoint',
            output='screen'
        )
    print(f'Invalid redux value for target key : {target}')
    return None

def get_motor_sim_action(config):
    target = config.pop("model", 0)
    if target == 1:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance1_motor_sim',
            output='screen'
        )
    if target == 2:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance2_motor_sim',
            output='screen'
        )
    print(f'Invalid motor_sim model : {target} (1 for lance-1, 2 for lance-2)')
    return None

def find_luna_sim_root():
    """LunaSIM is not a ROS package: use LUNASIM_ROOT, or the luna-sim
    checkout in this workspace's src/ (<ws>/install/lance -> <ws>/src)."""
    root = os.environ.get('LUNASIM_ROOT')
    if root:
        return root
    workspace = os.path.dirname(os.path.dirname(get_package_prefix('lance')))
    return os.path.join(workspace, 'src', 'luna-sim')

def get_luna_sim_action(config):
    """Run `lunasim bridge`. Each key becomes a flag: `start: [x, y, yaw]`
    -> `--start x y yaw`, `cpu: true` -> `--cpu`. See luna-sim
    docs/ros-bridge.md for the flags. With `menu`, LunaSIM asks for the arena
    first, and closing that menu ends the launch."""
    root = config.pop('root', None) or find_luna_sim_root()
    python = config.pop('python', None)
    if python is None:
        venv_python = os.path.join(root, '.venv', 'bin', 'python')
        python = venv_python if os.path.exists(venv_python) else 'python3'
    if not os.path.isdir(os.path.join(root, 'lunasim')):
        print(f'LunaSIM not found at {root}: check out the luna-sim '
              'submodule or set LUNASIM_ROOT')
        return None
    on_exit = [Shutdown(reason='LunaSIM ended')] if config.get('menu') else None
    command = [python, '-m', 'lunasim', 'bridge']
    for key, value in config.items():
        flag = '--' + key.replace('_', '-')
        if value is True:
            command.append(flag)
        elif value is False or value is None:
            continue
        elif isinstance(value, list):
            command.extend([flag, *map(str, value)])
        else:
            command.extend([flag, str(value)])
    return ExecuteProcess(cmd=command, cwd=root, output='screen',
                          name='lunasim_bridge', sigterm_timeout='5',
                          on_exit=on_exit)

def get_robot_control_action(config):
    target = config.pop("controller", 0)
    if target == 1:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance1_controller',
            output='screen'
        )
    if target == 2:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance2_controller',
            output='screen'
        )
    print(
        f'Invalid controller target : {target} (1 for lance-1, 2 for lance-2)')
    return None

def get_mission_control_action(config):
    target = config.pop("controller", 0)
    if target == 1:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance1_mission_control',
            output='screen'
        )
    if target == 2:
        return NodeAction(config).format_node(
            package='lance',
            executable='lance2_mission_control',
            output='screen'
        )
    print(
        f'Invalid controller target : {target} (1 for lance-1, 2 for lance-2)')
    return None

def get_robot_actions(config, launch_args={}):
    a = []
    if 'multiscan_driver' in config:
        a.append(get_multiscan_driver_action(config['multiscan_driver']))

    # if 'phoenix5_driver' in config:
    #     a.append(get_phx5_action(config['phoenix5_driver']))
    # if 'phoenix6_driver' in config:
    #     a.append(get_phx6_action(config['phoenix6_driver']))
    if 'hopper_fullness' in config:
        a.append(get_hopper_fullness_action(config['hopper_fullness']))

    if 'redux' in config:
        a.append(get_redux_action(config['redux']))
    if 'motor_sim' in config:
        a.append(get_motor_sim_action(config['motor_sim']))
    if 'luna_sim' in config:
        luna_sim = get_luna_sim_action(config['luna_sim'])
        if luna_sim is not None:
            a.append(luna_sim)
    if 'robot_control' in config:
        a.append(get_robot_control_action(config['robot_control']))
    if 'mission_control' in config:
        a.append(get_mission_control_action(config['mission_control']))
    return a


def launch(context, *args, **kwargs):
    actions = []

    launch_args = parse_launch_args(context.argv)
    json_data = try_load_json_from_args(launch_args, DEFAULT_JSON_PATH)
    config = preprocess_launch_json(json_data, launch_args)

    actions.extend(get_util_actions(config, launch_args))
    actions.extend(get_phoenix_actions(config))
    actions.extend(get_robot_actions(config, launch_args))

    if HAVE_PERCEPTION_UTILS:
        actions.extend(get_perception_actions(config))
    else:
        print("Failed to load 'Cardinal Perception' launch utils!")

    if HAVE_SIM_UTILS:
        actions.extend(get_sim_actions(config, launch_args))
    else:
        print("Failed to load 'csm-sim' launch utils! " +
              "The simulation package can be cloned from " +
              "https://gitlab.com/csm2.0/csm-sim if not already done!")

    return actions


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch),
    ])
