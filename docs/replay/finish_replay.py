"""Overlay the recorded mission state on rendered frames, and make a contact sheet."""

import argparse
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont, ImageOps

FPS = 30
COLORS = ("#72e4ef", "#ffc17c", "#c6b7ff")
PALE = "#edf6fa"
DIM = "#a7bfce"
ACCENT = "#9bf0bc"
FAIL = "#ff9b86"
STATES = {
    "idle": "Idle", "takeoff": "Takeoff", "outbound": "Outbound", "survey": "Survey",
    "hold": "Hold", "return_home": "Returning", "landing": "Landing", "landed": "Landed",
    "failed": "Failed",
}
KEY_FRAMES = (
    (0, "00.0 s   Ready for takeoff"),
    (60, "02.0 s   Climb and outbound"),
    (300, "10.0 s   Failure and task transfer"),
    (375, "12.5 s   Drone 0 surveys task 1"),
    (525, "17.5 s   All nine cells complete"),
    (705, "23.5 s   Drone 0 has landed"),
    (930, "31.0 s   Drone 2 descends"),
    (1000, "33.0 s   Both survivors landed"),
)


def milestones(frames):
    crash = next(f for f in frames if any(e["kind"] == "crash" for e in f["events"]))
    transfers = [e for e in crash["events"] if e["kind"] == "reassignment"]
    recovered = ", ".join(str(e["task_id"]) for e in transfers[:-1])
    recovered += f" and {transfers[-1]['task_id']}"
    loss = next(e for e in crash["events"] if e["kind"] == "crash")
    summary = (f"Drone {loss['drone_id']} lost", f"Drone {transfers[0]['drone_id']} takes",
               f"tasks {recovered}.")
    complete = next(f for f in frames if f["completed_tasks"] == f["total_tasks"])
    first_landing = next(f for f in frames if any(d["state"] == "landed" for d in f["drones"]))
    return crash["time_s"], summary, complete["time_s"], first_landing["time_s"]


def event_at(seconds, frame, events):
    crash_time, crash_summary, complete_time, first_landing = events
    if frame["status"] == "completed":
        return ("Mission complete", "Both survivors landed.", "All 9 cells surveyed."), ACCENT
    if frame["drones"][2]["state"] == "landing":
        return ("Final approach", "Drone 2 descends", "to its launch pad."), COLORS[2]
    if seconds >= first_landing:
        return ("First touchdown", "Drone 0 is home.", "Drone 2 is returning."), COLORS[0]
    if seconds >= complete_time:
        message = "Survivors head home." if frame["drones"][0]["state"] == "return_home" else "Return follows."
        return ("Coverage complete", "All 9 cells surveyed.", message), ACCENT
    if seconds >= crash_time + 3.5:
        return ("Survey resumes", "Drone 0 works the", "reassigned cells."), COLORS[0]
    if seconds >= crash_time:
        return crash_summary, FAIL
    if frame["completed_tasks"] > 0:
        return ("Survey underway", "Cell strips show", "recorded ownership."), COLORS[0]
    return ("Fleet launch", "Three drones head", "to the survey grid."), COLORS[0]


def overlay(width, height):
    ratio = width / 1920
    layer = Image.new("RGBA", (width, height))
    draw = ImageDraw.Draw(layer)
    # Darken the empty studio to the left of the model to keep the panel legible.
    for x in range(min(width, round(710 * ratio))):
        shade = 1 - x / (710 * ratio)
        draw.line((x, 0, x, height), fill=(9, 18, 28, int(237 * shade ** 0.52)))

    def box(coords, fill, radius=0, outline=None):
        bounds = tuple(round(v * ratio) for v in coords)
        if radius:
            draw.rounded_rectangle(bounds, radius=round(radius * ratio), fill=fill, outline=outline,
                                   width=max(1, round(ratio)))
        else:
            draw.rectangle(bounds, fill=fill)

    box((43, 42, 455, 1037), (12, 25, 37, 246), 27, (78, 112, 130, 228))
    box((72, 82, 83, 109), "#6cd9e5", 4)
    box((72, 236, 425, 238), "#2c4556")
    box((72, 437, 425, 439), "#2c4556")
    box((72, 910, 425, 912), "#2c4556")
    return layer


def compose(image, index, data, events, fonts, base, run_min):
    width, _ = image.size
    ratio = width / 1920
    result = Image.alpha_composite(image.convert("RGBA"), base)
    draw = ImageDraw.Draw(result)
    frame = data[min(index // 15, len(data) - 1)]
    seconds = frame["time_s"]
    film_time = min(index / FPS, data[-1]["time_s"])

    def label(x, y, text, size, color=PALE, weight="regular", anchor="lt"):
        draw.text((round(x * ratio), round(y * ratio)), text, font=fonts[weight, size],
                  fill=color, anchor=anchor)

    def rectangle(coords, color, radius):
        draw.rounded_rectangle(tuple(round(v * ratio) for v in coords),
                               radius=max(1, round(radius * ratio)), fill=color)

    label(99, 79, "FIELDFLEET", 36, PALE, "bold")
    label(72, 131, "Survey replay", 54, PALE, "bold")
    label(72, 198, "Crash recovery · Seed 42", 29, DIM)
    label(72, 269, "SIM TIME", 27, DIM, "bold")
    label(280, 269, "SURVEYED", 27, DIM, "bold")
    label(72, 313, f"{math.floor(film_time * 10 + 1e-6) / 10:04.1f}", 67, PALE, "bold")
    label(219, 339, "s", 32, DIM)
    label(281, 313, f"{frame['completed_tasks']}/{frame['total_tasks']}", 67,
          ACCENT if frame["completed_tasks"] == frame["total_tasks"] else PALE, "bold")
    rectangle((72, 400, 425, 406), "#263b4c", 3)
    extent = 353 * film_time / data[-1]["time_s"]
    if extent >= 3:
        rectangle((72, 400, 72 + extent, 406), "#66b7c5", 3)
    crash_x = 72 + 353 * events[0] / data[-1]["time_s"]
    rectangle((crash_x - 2, 394, crash_x + 2, 412), FAIL, 2)

    for row, drone in enumerate(frame["drones"]):
        y = 471 + 70 * row
        color = COLORS[drone["id"]]
        rectangle((72, y + 8, 87, y + 23), color, 5)
        label(102, y, f"Drone {drone['id']}", 32, PALE, "bold")
        label(258, y, STATES[drone["state"]], 31, FAIL if drone["failed"] else color, "bold")
        if drone["task_id"] is not None:
            label(259, y + 34, f"Task {drone['task_id']}", 24, DIM)

    text, tone = event_at(seconds, frame, events)
    rectangle((72, 710, 425, 876), "#182e40", 15)
    rectangle((72, 729, 77, 857), tone, 2)
    label(93, 733, text[0], 35, tone, "bold")
    label(93, 784, text[1], 32, PALE)
    label(93, 825, text[2], 32, PALE)

    label(72, 932, "Sampled separation", 28, DIM, "bold")
    separation = frame["min_separation_m"]
    label(72, 973, f"{separation:.1f} m", 35, PALE, "bold")
    label(416, 979, f"{run_min:.1f} m run min", 26, DIM, anchor="rt")
    return result.convert("RGB")


def font_library(options, scale):
    sizes = (24, 26, 27, 28, 29, 31, 32, 35, 36, 54, 67)
    return {(weight, size): ImageFont.truetype(str(path), round(size * scale))
            for weight, path in (("regular", options.regular), ("bold", options.bold))
            for size in sizes}


def contact_sheet(options, keyed_frames):
    sheet = Image.new("RGB", (1320, 1660), "#0e1a25")
    draw = ImageDraw.Draw(sheet)
    title = ImageFont.truetype(str(options.bold), 38)
    subtitle = ImageFont.truetype(str(options.regular), 25)
    tag = ImageFont.truetype(str(options.bold), 21)
    draw.text((24, 21), "FieldFleet · Seed 42 crash recovery", fill=PALE, font=title)
    draw.text((25, 69), "Recorded ROS 2 telemetry rendered in Blender Eevee", fill=DIM, font=subtitle)
    for i, (index, caption) in enumerate(KEY_FRAMES):
        x, y = 24 + (i % 2) * 645, 115 + (i // 2) * 383
        preview = ImageOps.contain(keyed_frames[index], (627, 353), Image.Resampling.LANCZOS)
        sheet.paste(preview, (x, y))
        draw.text((x, y + 354), caption, fill=PALE, font=tag)
    sheet.save(options.sheet, quality=91, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--regular", type=Path, required=True)
    parser.add_argument("--bold", type=Path, required=True)
    parser.add_argument("--sheet", type=Path)
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    data = json.loads(options.frames.read_text(encoding="utf-8"))["frames"]
    events = milestones(data)
    run_min = min(f["min_separation_m"] for f in data)
    pictures = sorted(options.scene.glob("scene_*.png"))
    if not pictures:
        raise ValueError("No rendered scene frames found")
    with Image.open(pictures[0]) as first:
        base = overlay(*first.size)
        fonts = font_library(options, first.width / 1920)
    keys = dict(KEY_FRAMES)
    keyed_frames = {}
    for path in pictures:
        index = int(path.stem.rsplit("_", 1)[-1])
        with Image.open(path) as scene:
            frame = compose(scene, index, data, events, fonts, base, run_min)
        frame.save(options.output / f"replay_{index:04d}.png", compress_level=1)
        if options.sheet and index in keys:
            keyed_frames[index] = frame
    if options.sheet:
        contact_sheet(options, keyed_frames)


if __name__ == "__main__":
    main()
