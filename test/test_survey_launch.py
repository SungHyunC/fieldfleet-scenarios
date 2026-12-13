import json
import os
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
from launch_testing.markers import keep_alive
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import String
import yaml

from survey_expectations import check_survey


@keep_alive
def generate_test_description():
    seed = int(os.environ.get("FIELDFLEET_SEED", "42"))
    supplied = os.environ.get("FIELDFLEET_TEST_OUTPUT")
    scratch = None if supplied else TemporaryDirectory(prefix="fieldfleet-test-")
    bags = Path(supplied or scratch.name).resolve()
    bags.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("fieldfleet_scenarios"))
    launch_file = share / "launch" / "survey.launch.py"
    run = {}

    def start(context):
        name = LaunchConfiguration("scenario").perform(context)
        run.update(name=name, seed=seed, path=bags / name, scratch=scratch)
        if name == "tick_limit":
            config = yaml.safe_load((share / "scenarios" / "baseline.yaml").read_text())
            config.update(name=name, max_ticks=1)
            path = bags / "tick_limit.yaml"
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            node = Node(package="fieldfleet_scenarios", executable="fieldfleet_survey", output="screen",
                        parameters=[{"scenario_file": str(path), "seed": seed, "bag_dir": str(run["path"])}])
            return [node]
        outputs = [run["path"]]
        if name == "baseline":
            run["replay"] = bags / "baseline_replay"
            outputs.append(run["replay"])
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            launch_arguments={"scenario": name, "seed": str(seed), "bag_dir": str(path)}.items(),
        ) for path in outputs]

    return LaunchDescription([
        DeclareLaunchArgument("scenario"), OpaqueFunction(function=start), ReadyToTest(),
    ]), {"run": run}


def read_bag(test, path):
    test.assertTrue((path / "metadata.yaml").is_file())
    database, = path.glob("*.db3")
    with sqlite3.connect(f"{database.as_uri()}?mode=ro", uri=True) as connection:
        test.assertEqual(connection.execute("PRAGMA quick_check").fetchone(), ("ok",))
        test.assertEqual(connection.execute("SELECT name, type, serialization_format FROM topics").fetchall(),
                         [("/fieldfleet/frames", "std_msgs/msg/String", "cdr")])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    messages = []
    frames = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        test.assertEqual(topic, "/fieldfleet/frames")
        test.assertEqual(stamp, 1_000_000_000 + len(frames) * 500_000_000)
        messages.append((stamp, data))
        frames.append(json.loads(deserialize_message(data, String).data))
    return frames, messages


class TestRun(unittest.TestCase):
    def test_result_logged(self, proc_output, proc_info, run):
        proc_output.assertWaitFor("Survey result", timeout=25)
        # Active tests trigger launch shutdown when they finish. Wait for each node
        # to return on its own so the harness cannot interrupt rclcpp teardown.
        process_count = 2 if "replay" in run else 1
        for index in range(1, process_count + 1):
            proc_info.assertWaitForShutdown(process=f"fieldfleet_survey-{index}", timeout=10)


@launch_testing.post_shutdown_test()
class TestCompletedBag(unittest.TestCase):
    def test_exit(self, proc_info, run):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[2 if run["name"] == "tick_limit" else 0])

    def test_fleet_semantics(self, run):
        frames, messages = read_bag(self, run["path"])
        if run["name"] == "tick_limit":
            self.assertEqual([frame["tick"] for frame in frames], [0, 1])
            self.assertEqual(frames[-1]["status"], "incomplete")
            self.assertEqual(frames[-1]["completed_tasks"], 0)
            return
        check_survey(self, frames, run["name"], run["seed"])
        if "replay" in run:
            _, replay_messages = read_bag(self, run["replay"])
            self.assertEqual(messages, replay_messages)
