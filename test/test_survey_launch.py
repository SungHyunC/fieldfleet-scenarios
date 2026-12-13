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
import launch_testing
from launch_testing.actions import ReadyToTest
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import String

from survey_expectations import check_survey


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
        outputs = [run["path"]]
        if name == "baseline":
            run["replay"] = bags / "baseline_replay"
            outputs.append(run["replay"])
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            launch_arguments={"scenario": name, "seed": str(seed), "bag_dir": str(path)}.items(),
        ) for path in outputs] + [ReadyToTest()]

    return LaunchDescription([
        DeclareLaunchArgument("scenario"), OpaqueFunction(function=start),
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
    def test_result_logged(self, proc_output):
        proc_output.assertWaitFor("Survey result", timeout=25)


@launch_testing.post_shutdown_test()
class TestCompletedBag(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_fleet_semantics(self, run):
        frames, messages = read_bag(self, run["path"])
        check_survey(self, frames, run["name"], run["seed"])
        if "replay" in run:
            _, replay_messages = read_bag(self, run["replay"])
            self.assertEqual(messages, replay_messages)
