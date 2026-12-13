"""Export and verify the seed-42 crash telemetry from the CI SQLite3 bag."""

import argparse
import hashlib
import itertools
import json
import math
import sqlite3
import struct
from contextlib import closing
from pathlib import Path


TOPIC = ("/fieldfleet/frames", "std_msgs/msg/String", "cdr")
CI_DATABASE_SHA256 = "b64eb8164c0d5f6291c57b85f8c0a2a274879c94017bb9a77d36f9a536c90481"
CDR_STREAM_SHA256 = "d4d1919f5a4980652ce33fafa75fac0fd5c3dfbdfb9e1b57aaa40897bf06bb9f"


def cdr_string(data):
    # ROS 2 CDR encapsulation, followed by the length including the terminal NUL.
    order = {b"\x00\x00": ">", b"\x00\x01": "<"}.get(data[:2])
    if order is None or len(data) < 9:
        raise ValueError("Invalid CDR string header")
    length, = struct.unpack_from(order + "I", data, 4)
    if len(data) < 8 + length or length < 1 or data[7 + length] != 0:
        raise ValueError("Invalid CDR string length")
    return data[8:7 + length].decode("utf-8")


def read_bag(path):
    frames = []
    digest = hashlib.sha256()
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        topic = db.execute(
            "SELECT id FROM topics WHERE name=? AND type=? AND serialization_format=?",
            TOPIC,
        ).fetchone()
        if topic is None:
            raise ValueError(f"Missing required CDR topic {TOPIC[0]}")
        for stamp, raw in db.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp, id", topic
        ):
            frame = json.loads(cdr_string(raw))
            frame["bag_stamp_ns"] = stamp
            frames.append(frame)
            digest.update(struct.pack(">qQ", stamp, len(raw)))
            digest.update(raw)
    return frames, digest.hexdigest()


def verify_story(frames):
    if len(frames) != 67:
        raise ValueError("Expected 67 samples")
    for tick, frame in enumerate(frames):
        sample = (frame["scenario"], frame["seed"], frame["tick"], frame["time_s"], frame["bag_stamp_ns"])
        if sample != ("crash", 42, tick, tick / 2, (tick + 2) * 500_000_000):
            raise ValueError(f"Unexpected sample identity at frame {tick}")
        positions = [(d["x_m"], d["y_m"], d["z_m"]) for d in frame["drones"] if not d["failed"]]
        separation = min(math.dist(a, b) for a, b in itertools.combinations(positions, 2))
        if not math.isclose(frame["min_separation_m"], separation, abs_tol=1e-8):
            raise ValueError(f"Sampled separation differs from recorded positions at frame {tick}")

    crash = frames[20]
    failed = crash["drones"][1]
    reassignments = [e for e in crash["events"] if e["kind"] == "reassignment"]
    expected = [f"task {task} reassigned from drone 1 to drone 0" for task in (1, 4, 7)]
    if crash["completed_tasks"] != 3 or not failed["failed"] or failed["state"] != "failed":
        raise ValueError("Unexpected crash state at 10.0 s")
    if [event["detail"] for event in reassignments] != expected:
        raise ValueError("Unexpected task reassignments")
    owners = {task["id"]: task["owner"] for task in crash["tasks"]}
    if any(owners[task] != 0 for task in (1, 4, 7)):
        raise ValueError("Unexpected task ownership at the crash tick")
    if any(frame["drones"][1] != failed for frame in frames[20:]):
        raise ValueError("Failed drone did not retain its recorded state and pose")

    final = frames[-1]
    if final["completed_tasks"] != 9 or final["total_tasks"] != 9:
        raise ValueError("Expected nine completed cells")
    if any(final["drones"][i]["state"] != "landed" for i in (0, 2)):
        raise ValueError("Expected both survivors to be landed")
    complete = next(f for f in frames if f["completed_tasks"] == 9)
    if complete["time_s"] != 17.5:
        raise ValueError("Unexpected survey completion time")
    if min(f["min_separation_m"] for f in frames if f["min_separation_m"] is not None) != 4:
        raise ValueError("Unexpected sampled minimum separation")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("database", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--allow-rebuilt-db", action="store_true",
                        help="Accept a rebuilt SQLite file only if its CDR stream matches the CI recording.")
    options = parser.parse_args()
    database_sha256 = hashlib.sha256(options.database.read_bytes()).hexdigest()
    if database_sha256 != CI_DATABASE_SHA256 and not options.allow_rebuilt_db:
        raise ValueError(f"Unexpected CI database SHA-256: {database_sha256}")
    frames, stream_sha256 = read_bag(options.database)
    if stream_sha256 != CDR_STREAM_SHA256:
        raise ValueError(f"Unexpected CDR stream SHA-256: {stream_sha256}")
    verify_story(frames)
    options.output.write_text(
        json.dumps({"database_sha256": database_sha256, "stream_sha256": stream_sha256, "frames": frames}),
        encoding="utf-8",
    )
    print(f"Verified {len(frames)} samples from 0.0 to 33.0 s. CDR stream SHA-256: {stream_sha256}")


if __name__ == "__main__":
    main()
