from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def require_success(event, _context):
    if event.returncode != 0:
        raise RuntimeError(f"fieldfleet_survey exited with status {event.returncode}")


def survey_actions(context):
    name = LaunchConfiguration("scenario").perform(context)
    custom_path = LaunchConfiguration("scenario_file").perform(context)
    if custom_path:
        config = Path(custom_path)
    else:
        if name not in {"baseline", "crash", "blocked", "proximity"}:
            raise ValueError(f"Unknown bundled scenario {name!r}")
        share = Path(get_package_share_directory("fieldfleet_scenarios"))
        config = share / "scenarios" / f"{name}.yaml"
    if not config.is_file():
        raise FileNotFoundError(config)

    survey = Node(
        package="fieldfleet_scenarios",
        executable="fieldfleet_survey",
        output="screen",
        parameters=[{
            "scenario_file": str(config.resolve()),
            "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
            "bag_dir": ParameterValue(LaunchConfiguration("bag_dir"), value_type=str),
        }],
    )
    return [RegisterEventHandler(OnProcessExit(target_action=survey, on_exit=require_success)), survey]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="baseline", description="Bundled scenario name"),
        DeclareLaunchArgument("scenario_file", default_value="", description="Optional custom YAML file"),
        DeclareLaunchArgument("seed", default_value="42", description="Signed integer movement-cadence seed"),
        DeclareLaunchArgument("bag_dir", default_value="survey-bag", description="New SQLite3 bag directory"),
        OpaqueFunction(function=survey_actions),
    ])
