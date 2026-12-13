"""Scenario-specific and shared invariants for decoded fleet frames."""

from itertools import combinations
import math


def xyz(drone):
    return tuple(drone[f"{axis}_m"] for axis in "xyz")


def crosses(a, b, rect):
    # Horizontal travel is cardinal. This tests the entire segment, including endpoints.
    return all(
        min(a[i], b[i]) <= rect[f"{axis}max_m"]
        and max(a[i], b[i]) >= rect[f"{axis}min_m"]
        for i, axis in enumerate("xy")
    )


def check_survey(test, frames, scenario, seed):
    test.assertGreater(len(frames), 10)
    test.assertEqual(frames[-1]["status"], "completed")
    test.assertEqual(frames[-1]["completed_tasks"], 9)
    test.assertEqual([d["state"] for d in frames[-1]["drones"]],
                     ["landed", "failed" if scenario == "crash" else "landed", "landed"])
    catalog = {task["id"]: (task["x_m"], task["y_m"]) for task in frames[0]["task_catalog"]}
    test.assertEqual(set(catalog), set(range(9)))

    threshold = 2.5 if scenario == "proximity" else 1.25
    previous = None
    states = ["idle"] * 3
    completed = set()
    alert_entries = set()
    timeline = []
    moves = [0, 0, 0]
    allowed = {
        ("idle", "takeoff"), ("takeoff", "outbound"), ("outbound", "survey"),
        ("survey", "hold"), ("hold", "outbound"), ("hold", "return_home"),
        ("return_home", "landing"), ("landing", "landed"),
    }
    if scenario == "blocked":
        allowed.update({("takeoff", "hold"), ("hold", "takeoff"), ("outbound", "hold")})
    for tick, frame in enumerate(frames):
        test.assertEqual(frame["schema_version"], 1)
        test.assertEqual((frame["scenario"], frame["seed"], frame["tick"], frame["time_s"]),
                         (scenario, seed, tick, tick * 0.5))
        test.assertEqual(frame["total_tasks"], 9)
        test.assertEqual(frame["status"], "completed" if tick == len(frames) - 1 else "running")
        test.assertEqual([d["id"] for d in frame["drones"]], [0, 1, 2])
        test.assertEqual([t["id"] for t in frame["tasks"]], list(range(9)))
        active = {drone["id"] for drone in frame["drones"] if not drone["failed"]}
        owners = {t["id"]: t["owner"] for t in frame["tasks"] if t["status"] == "assigned"}
        test.assertTrue(all(owner in active for owner in owners.values()))
        test.assertTrue(all((t["owner"] is None) == (t["status"] != "assigned") for t in frame["tasks"]))
        test.assertFalse(any(t["status"] == "pending" for t in frame["tasks"]))
        test.assertEqual(frame["completed_tasks"] + len(owners), 9)
        test.assertEqual(frame["no_fly_zones"], [{"xmin_m": 4.0, "ymin_m": 2.0, "xmax_m": 6.0, "ymax_m": 10.0}])
        test.assertEqual(bool(frame["temporary_no_fly_zones"]), scenario == "blocked" and 3 <= tick < 11)

        new_alerts = set()
        for event in frame["events"]:
            kind, drone = event["kind"], event["drone_id"]
            test.assertEqual(kind, kind.lower())
            test.assertIsInstance(event["detail"], str)
            timeline.append((tick, event))
            if kind == "transition":
                test.assertEqual(event["from"], states[drone])
                if event["to"] == "failed":
                    test.assertEqual((scenario, tick, drone, event["reason"]),
                                     ("crash", 20, 1, "critical_fault"))
                else:
                    test.assertIn((event["from"], event["to"]), allowed)
                states[drone] = event["to"]
            elif kind == "task_completed":
                task = event["task_id"]
                test.assertNotIn(task, completed)
                test.assertEqual(previous["tasks"][task]["owner"], drone)
                test.assertEqual(previous["drones"][drone]["state"], "survey")
                test.assertEqual(previous["drones"][drone]["task_id"], task)
                completed.add(task)
            elif kind == "assignment":
                test.assertEqual(owners[event["task_id"]], drone)
            elif kind == "separation":
                pair = drone, event["other_drone_id"]
                test.assertNotIn(pair, new_alerts)
                test.assertAlmostEqual(event["distance_m"],
                                       math.dist(*(xyz(frame["drones"][i]) for i in pair)))
                new_alerts.add(pair)

        test.assertEqual(completed, {t["id"] for t in frame["tasks"] if t["status"] == "completed"})
        test.assertEqual([d["state"] for d in frame["drones"]], states)
        ranges = {pair: math.dist(*(xyz(frame["drones"][i]) for i in pair))
                  for pair in combinations(sorted(active), 2)}
        test.assertAlmostEqual(frame["min_separation_m"], min(ranges.values()))
        active_alerts = {pair for pair, distance in ranges.items() if distance < threshold}
        test.assertEqual(new_alerts, active_alerts - alert_entries)
        alert_entries = active_alerts

        for drone in frame["drones"]:
            index = drone["id"]
            current = xyz(drone)
            test.assertTrue(all(math.isfinite(v) for v in current))
            test.assertGreaterEqual(current[2], 0)
            if drone["task_id"] is not None:
                test.assertEqual(owners[drone["task_id"]], index)
            if drone["state"] == "survey":
                for actual, target in zip(current[:2], catalog[drone["task_id"]]):
                    test.assertAlmostEqual(actual, target)
            if drone["state"] == "landed":
                for actual, home in zip(current, xyz(frames[0]["drones"][index])):
                    test.assertAlmostEqual(actual, home)
            prior = previous["drones"][index] if previous else drone
            start = xyz(prior)
            dx, dy = (abs(current[i] - start[i]) for i in range(2))
            if dx + dy > 1e-6:
                test.assertAlmostEqual(dx + dy, 2.0)
                test.assertAlmostEqual(min(dx, dy), 0.0)
                test.assertIn(prior["state"], {"outbound", "return_home"})
                test.assertEqual(tick % drone["movement_period_ticks"], 0)
                moves[index] += 1
            if drone["failed"]:
                test.assertEqual(current, start)
            for zone in frame["no_fly_zones"] + frame["temporary_no_fly_zones"]:
                test.assertFalse(crosses(start, current, zone), (scenario, tick, index, start, current))
        previous = frame

    test.assertTrue(all(moves))
    crashed = [(tick, e["drone_id"]) for tick, e in timeline if e["kind"] == "crash"]
    reassignments = [(tick, e) for tick, e in timeline if e["kind"] == "reassignment"]
    if scenario == "crash":
        test.assertEqual(crashed, [(20, 1)])
        unfinished = {t["id"] for t in frames[19]["tasks"] if t["owner"] == 1}
        test.assertTrue(unfinished)
        test.assertEqual({e["task_id"] for _, e in reassignments}, unfinished)
        test.assertEqual(len(reassignments), len(unfinished))
        for tick, e in reassignments:
            test.assertEqual((tick, e["from_drone_id"]), (20, 1))
            test.assertIn(e["drone_id"], {0, 2})
            test.assertEqual(frames[tick]["tasks"][e["task_id"]]["owner"], e["drone_id"])
    else:
        test.assertFalse(crashed or reassignments)
    reasons = [(tick, e["drone_id"], e["reason"]) for tick, e in timeline if e["kind"] == "transition"]
    if scenario == "blocked":
        for drone in range(3):
            test.assertIn((3, drone, "mission_route_lost"), reasons)
            test.assertIn((11, drone, "conditions_restored"), reasons)
            anchor = xyz(frames[3]["drones"][drone])
            for frame in frames[3:11]:
                test.assertEqual(frame["drones"][drone]["state"], "hold")
                test.assertEqual(xyz(frame["drones"][drone]), anchor)
    else:
        test.assertFalse(any(reason == "mission_route_lost" for _, _, reason in reasons))
    alerts = [(tick, e) for tick, e in timeline if e["kind"] == "separation"]
    test.assertEqual(bool(alerts), scenario == "proximity")
    if scenario == "proximity":
        test.assertTrue(any(all(frames[tick]["drones"][i]["z_m"] > 0
                                 for i in (event["drone_id"], event["other_drone_id"]))
                            for tick, event in alerts))
