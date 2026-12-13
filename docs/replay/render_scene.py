"""Render the recorded FieldFleet flight as an Eevee diorama."""

import argparse
import bisect
import json
import math
import sys
import time
from pathlib import Path

import bpy
from mathutils import Vector

FPS = 30
COLORS = ("54d9e3", "f4ac59", "b1a2fa")
EDGE_COLORS = ("257c86", "995729", "6755aa")
FAIL_COLOR = "ff665a"


def rgb(hex_color):
    srgb = [int(hex_color[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return tuple(t / 12.92 if t < 0.04045 else ((t + 0.055) / 1.055) ** 2.4 for t in srgb)


def material(name, hex_color, roughness=0.55, metallic=0, glow=0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb(hex_color), 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    for key, value in {
        "Base Color": mat.diffuse_color, "Roughness": roughness, "Metallic": metallic,
        "Emission Color": mat.diffuse_color, "Emission Strength": glow,
    }.items():
        shader.inputs[key].default_value = value
    return mat


def terrain_material():
    mat = material("Basalt aggregate", "44575b")
    nodes = mat.node_tree.nodes
    link = mat.node_tree.links.new
    coordinates = nodes.new("ShaderNodeTexCoord")
    broad = nodes.new("ShaderNodeTexNoise")
    broad.inputs["Scale"].default_value = 0.75
    broad.inputs["Detail"].default_value = 3
    link(coordinates.outputs["Object"], broad.inputs["Vector"])
    tones = nodes.new("ShaderNodeValToRGB")
    tones.color_ramp.elements[0].color = (*rgb("324448"), 1)
    tones.color_ramp.elements[1].color = (*rgb("566466"), 1)
    link(broad.outputs["Fac"], tones.inputs[0])
    grit = nodes.new("ShaderNodeTexNoise")
    grit.inputs["Scale"].default_value = 31
    link(coordinates.outputs["Object"], grit.inputs["Vector"])
    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.19
    bump.inputs["Distance"].default_value = 0.032
    link(grit.outputs["Fac"], bump.inputs["Height"])
    shader = nodes.get("Principled BSDF")
    link(bump.outputs[0], shader.inputs["Normal"])
    link(tones.outputs[0], shader.inputs["Base Color"])
    return mat


def finish(obj, name, mat, parent=None, bevel=0):
    obj.name = name
    obj.parent = parent
    obj.data.materials.append(mat)
    if bevel:
        modifier = obj.modifiers.new("Machined edge", "BEVEL")
        modifier.width = bevel
        modifier.segments = 3
        modifier = obj.modifiers.new("Weighted normals", "WEIGHTED_NORMAL")
        modifier.keep_sharp = True
    return obj


def box(name, pos, size, mat, bevel=0, parent=None):
    bpy.ops.mesh.primitive_cube_add(size=1, location=pos)
    obj = bpy.context.object
    for vertex in obj.data.vertices:
        for axis, factor in enumerate(size):
            vertex.co[axis] *= factor
    return finish(obj, name, mat, parent, bevel)


def cylinder(name, pos, radius, depth, mat, sides=32, parent=None, bevel=0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=sides, radius=radius, depth=depth, location=pos)
    return finish(bpy.context.object, name, mat, parent, bevel)


def empty(name, pos=(0, 0, 0), parent=None):
    obj = bpy.data.objects.new(name, None)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    obj.location = pos
    return obj


def beam(name, start, end, size, mat, parent=None, bevel=0):
    start, end = Vector(start), Vector(end)
    delta = end - start
    obj = box(name, (start + end) / 2, (*size, delta.length), mat, bevel, parent)
    obj.rotation_euler = delta.to_track_quat("Z", "Y").to_euler()
    return obj


def line(name, points, width, mat, parent=None):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 1
    curve.bevel_depth = width
    curve.bevel_resolution = 2
    spline = curve.splines.new("POLY")
    spline.points.add(len(points) - 1)
    for slot, point in zip(spline.points, points):
        slot.co = (*point, 1)
    obj = bpy.data.objects.new(name, curve)
    bpy.context.collection.objects.link(obj)
    return finish(obj, name, mat, parent)


def text_on_ground(name, text, pos, size, mat, rotation=0, parent=None):
    curve = bpy.data.curves.new(name, "FONT")
    curve.body = text
    curve.align_x = "CENTER"
    curve.align_y = "CENTER"
    curve.size = size
    curve.space_character = 1.12
    obj = bpy.data.objects.new(name, curve)
    bpy.context.collection.objects.link(obj)
    obj.location = pos
    obj.rotation_euler.z = rotation
    return finish(obj, name, mat, parent)


def ring(name, center, radius, width, mat, parent=None, span=math.tau):
    points = [
        (center[0] + radius * math.cos(i * span / 48),
         center[1] + radius * math.sin(i * span / 48), center[2])
        for i in range(49)
    ]
    return line(name, points, width, mat, parent)


def terrain(frame, owner_mats, legend):
    grid = material("Grid ink", "597071")
    plinth = material("Ceramic base", "17252f", 0.38, 0.2)
    trim = material("Anodized insert", "526d77", 0.42, 0.45)
    rim = material("Pad top", "303e44", 0.56, 0.12)
    signage = material("Survey stencil", "e7f0e9", glow=0.2)
    floor = material("Studio cyclorama", "1d2b39", 0.8)
    box("Cyclorama", (5, 5, -1.28), (200, 200, 0.25), floor)
    box("Diorama chassis", (6, 5, -0.76), (13.7, 11.7, 0.73), plinth, 0.17)
    box("Anodized reveal", (6, 5, -0.43), (13.63, 11.63, 0.12), trim, 0.05)
    box("Survey ground", (6, 5, -0.21), (13.58, 11.58, 0.38), terrain_material(), 0.12)
    for x in range(0, 13, 2):
        box("Grid east", (x, 5, -0.015), (0.016, 10, 0.014), grid)
    for y in range(0, 11, 2):
        box("Grid north", (6, y, -0.015), (12, 0.016, 0.014), grid)
    for x in range(13):
        box("East interval", (x, -0.22, -0.013), (0.019, 0.19 if x % 2 == 0 else 0.10, 0.02), trim)
    for y in range(11):
        box("North interval", (12.22, y, -0.013), (0.19 if y % 2 == 0 else 0.10, 0.019, 0.02), trim)

    for drone in frame["drones"]:
        i, x, y = drone["id"], drone["x_m"], drone["y_m"]
        cylinder("Recessed landing pad", (x, y, -0.012), 0.87, 0.024, rim)
        ring("Pad chromatic inlay", (x, y, 0.003), 0.76, 0.022, owner_mats[i])
        ring("Pad inner ring", (x, y, 0.002), 0.64, 0.009, trim)
        for direction in (-1, 1):
            box("Pad approach marking", (x + direction * 0.72, y, 0.006), (0.17, 0.065, 0.014), signage)
        text_on_ground("Pad number", f"P{i}", (x, y - 1.12, 0.013), 0.32, signage)

    no_fly = material("No-fly copper", "eda373", 0.62, glow=0.13)
    hatch = material("No-fly hatch", "957463", 0.7)
    restricted = material("No-fly base", "493b3c", 0.75)
    for zone in frame["no_fly_zones"]:
        x1, y1, x2, y2 = (zone[key] for key in ("xmin_m", "ymin_m", "xmax_m", "ymax_m"))
        x_mid, y_mid = (x1 + x2) / 2, (y1 + y2) / 2
        box("Recorded no-fly footprint", (x_mid, y_mid, -0.012), (x2 - x1, y2 - y1, 0.03), restricted)
        line("Recorded no-fly bounds", [(x1, y1, 0.026), (x2, y1, 0.026), (x2, y2, 0.026),
                                       (x1, y2, 0.026), (x1, y1, 0.026)], 0.025, no_fly)
        inset = 0.15
        for index in range(1, 16):
            offset = y1 - (x2 - x1) + index * (y2 - y1 + x2 - x1) / 16
            xa = max(x1 + inset, x1 + y1 + inset - offset)
            xb = min(x2 - inset, x1 + y2 - inset - offset)
            if xa < xb:
                line("No-fly diagonal", [(xa, offset + xa - x1, 0.018),
                                         (xb, offset + xb - x1, 0.018)], 0.012, hatch)
        box("No-fly lettering plate", (x_mid, y_mid, 0.016), (1.25, 3.65, 0.024), restricted, 0.07)
        text_on_ground("No-fly stencil", "NO-FLY ZONE", (x_mid, y_mid, 0.035), 0.38, no_fly, math.pi / 2)

    cells = {}
    for task in frame["task_catalog"]:
        i, x, y = task["id"], task["x_m"], task["y_m"]
        face = box(f"Survey cell {i}", (x, y, 0.014), (1.77, 1.77, 0.065), rim, 0.08)
        strip = box("Ownership inlay", (x, y - 0.70, 0.061), (1.29, 0.12, 0.022), owner_mats[i % 3], 0.035)
        text_on_ground("Survey cell number", str(i), (x, y + 0.04, 0.054), 0.73, signage)
        check = text_on_ground("Completed cell", "+", (x + 0.57, y + 0.56, 0.053), 0.28, legend["done_ink"])
        cells[i] = (face, strip, check)
    return cells


def quadcopter(drone_id, paint, metal, dark, glass, signal, trail_mat, fail):
    root = empty(f"Drone {drone_id} telemetry origin")
    box("Carbon chassis", (0, 0, 0.30), (0.72, 0.55, 0.17), dark, 0.075, root)
    box("Survey fairing", (0.035, 0, 0.43), (0.67, 0.49, 0.19), paint, 0.075, root)
    box("Electronics spine", (-0.075, 0, 0.535), (0.33, 0.30, 0.047), dark, 0.018, root)
    for side in (-1, 1):
        box("Hull rail", (0, side * 0.235, 0.38), (0.51, 0.046, 0.045), metal, 0.018, root)
        for notch in (-0.20, -0.12, -0.04):
            box("Cooling fin", (notch, side * 0.218, 0.484), (0.036, 0.06, 0.025), dark, 0.006, root)
        beam("Landing skid", (-0.38, side * 0.255, 0.023), (0.40, side * 0.255, 0.023),
             (0.055, 0.05), dark, root, 0.018)
        for x in (-0.22, 0.22):
            beam("Landing strut", (x, side * 0.16, 0.275), (x, side * 0.255, 0.035),
                 (0.047, 0.047), metal, root, 0.012)

    box("Survey camera gimbal", (0.28, 0, 0.208), (0.23, 0.235, 0.14), dark, 0.026, root)
    lens = cylinder("Survey lens surround", (0.405, 0, 0.216), 0.065, 0.046, metal, 24, root)
    lens.rotation_euler.y = math.pi / 2
    optic = cylinder("Survey lens glass", (0.434, 0, 0.216), 0.049, 0.02, glass, 24, root)
    optic.rotation_euler.y = math.pi / 2
    text_on_ground("Airframe identity", str(drone_id), (-0.075, 0, 0.561), 0.22, signal,
                   math.pi / 2, root)

    rotors = []
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
        x, y = sx * 0.58, sy * 0.51
        beam("Carbon arm", (sx * 0.19, sy * 0.16, 0.34), (x, y, 0.41),
             (0.115, 0.088), dark, root, 0.022)
        beam("Arm fairing", (sx * 0.30, sy * 0.25, 0.39), (x, y, 0.445),
             (0.074, 0.037), paint, root, 0.012)
        cylinder("Brushless motor", (x, y, 0.45), 0.127, 0.14, dark, 24, root, 0.014)
        cylinder("Motor cooling ring", (x, y, 0.49), 0.130, 0.033, metal, 24, root)
        cylinder("Navigation light", (x, y, 0.367), 0.047, 0.031, paint, 16, root)
        rotor = empty(f"Rotor {i + 1}", (x, y, 0.545), root)
        cylinder("Propeller hub", (0, 0, 0), 0.074, 0.056, dark, 20, rotor)
        cylinder("Propeller locknut", (0, 0, 0.041), 0.033, 0.03, metal, 12, rotor)
        for direction in (-1, 1):
            blade = box("Swept propeller blade", (direction * 0.168, direction * 0.018, 0.005),
                        (0.28, 0.078, 0.023), dark, 0.012, rotor)
            blade.rotation_euler.z = 0.15
            box("Propeller tip marking", (direction * 0.278, direction * 0.035, 0.02),
                (0.044, 0.064, 0.011), paint, 0.005, rotor)
        rotors.append(rotor)

    trail = line("Recent recorded positions", [(0, 0, 0)] * 6, 0.016, trail_mat)
    failure_mark = empty("Frozen sample highlight", parent=root)
    for k in range(4):
        arc = ring("Fault marker arc", (0, 0, 0.19), 1.02, 0.023, fail, failure_mark, math.pi / 3)
        arc.rotation_euler.z = k * math.pi / 2 + 0.13
    return root, rotors, trail, failure_mark


def aimed(obj, target):
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()


def light(name, kind, pos, color, energy, size, target):
    data = bpy.data.lights.new(name, kind)
    data.energy = energy
    data.color = rgb(color)
    if kind == "AREA":
        data.shape = "DISK"
        data.size = size
    else:
        data.angle = size
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.location = pos
    aimed(obj, target)


def setup_scene(options, first):
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = options.width
    scene.render.resolution_y = round(options.width * 9 / 16)
    scene.render.resolution_percentage = 100
    scene.render.fps = FPS
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.compression = 12
    scene.eevee.taa_render_samples = options.samples
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.world.use_nodes = True
    world = scene.world.node_tree.nodes.get("Background")
    world.inputs["Color"].default_value = (*rgb("829cb9"), 1)
    world.inputs["Strength"].default_value = 0.38
    light("Soft afternoon key", "SUN", (-7, -10, 20), "ffdfbc", 2.25, 0.095, (7, 5, 0))
    light("Sky bounce", "AREA", (1, -3, 13), "cce8ff", 1850, 13, (6, 5, 2))
    light("Cool edge", "AREA", (14, 12, 13), "b6d7ff", 2100, 9, (6, 5, 2))

    paint = [material(f"Drone {i} paint", color, 0.34, 0.35, 0.14) for i, color in enumerate(COLORS)]
    owner_edges = [material(f"Cell owner {i}", color, glow=0.1) for i, color in enumerate(EDGE_COLORS)]
    metal = material("Brushed alloy", "8b9fa9", 0.37, 0.67)
    dark = material("Carbon fiber", "283541", 0.31, 0.26)
    glass = material("Optical glass", "123541", 0.13, 0.7)
    signal = material("Identification lettering", "f2f6f9", glow=0.34)
    fail = material("Recorded fault marker", FAIL_COLOR, glow=0.4)
    legend = {
        "faces": [material(f"Assigned cell {i}", c) for i, c in enumerate(("38575c", "5b4a40", "4d4965"))],
        "done": material("Completed cell", "436d60", glow=0.04),
        "done_ink": material("Completed cell marking", "9bdfb6", glow=0.23),
    }
    cells = terrain(first, owner_edges, legend)
    models = [
        quadcopter(i, paint[i], metal, dark, glass, signal,
                    material(f"Drone {i} sample trail", COLORS[i], glow=0.26), fail)
        for i in range(3)
    ]

    camera_data = bpy.data.cameras.new("Replay camera")
    camera_data.lens = 40
    camera_data.shift_x = -0.126
    camera = bpy.data.objects.new("Replay camera", camera_data)
    bpy.context.collection.objects.link(camera)
    scene.camera = camera
    return scene, camera, models, cells, paint, legend


def point(drone):
    return Vector((drone["x_m"], drone["y_m"], drone["z_m"]))


def headings(samples):
    # Heading is illustrative. Interpolate the shortest turn toward sampled motion.
    angles = []
    for drone_id in range(3):
        angle = 0.0
        values = []
        for a, b in zip(samples, samples[1:]):
            delta = point(b["drones"][drone_id]) - point(a["drones"][drone_id])
            if abs(delta.x) + abs(delta.y) > 0.1:
                target = math.atan2(delta.y, delta.x)
                angle += (target - angle + math.pi) % math.tau - math.pi
            values.append(angle)
        angles.append(values + [angle])
    return angles


def mix(a, b, amount):
    return a + (b - a) * amount


def camera_at(camera, seconds):
    # Two clean cuts separate the low launch shot, survey overview, and landing.
    if seconds < 3.2:
        u = seconds / 3.2
        camera.location = Vector((-7.5, -17.5, 13.0)).lerp(Vector((-3.0, -20.0, 19.5)), u)
        target = Vector((5.3, 4.8, 0.9)).lerp(Vector((5.4, 4.5, 4.7)), u)
        camera.data.lens = mix(38, 31.8, u)
    elif seconds < 27.5:
        u = (seconds - 3.2) / 24.3
        camera.location = Vector((-3.5, -19, 25)).lerp(Vector((16.7, -18.5, 28)), u)
        target = Vector((6.0, 4.6, 4.5))
        camera.data.lens = mix(33.5, 35.5, u)
    else:
        u = min(1, max(0, (seconds - 30) / 3))
        u = u * u * (3 - 2 * u)
        camera.location = Vector((15, -15, 24)).lerp(Vector((13, -15.5, 16.5)), u)
        target = Vector((4.5, 5.2, 5.0)).lerp(Vector((5.7, 4.8, 1.15)), u)
        camera.data.lens = mix(27.5, 36.5, u)
    aimed(camera, target)


def render(options):
    samples = json.loads(options.frames.read_text(encoding="utf-8"))["frames"]
    times = [frame["time_s"] for frame in samples]
    rotor_stops = [
        next(f["time_s"] for f in samples if f["drones"][i]["state"] in ("failed", "landed"))
        for i in range(3)
    ]
    angles = headings(samples)
    scene, camera, models, cells, paint, legend = setup_scene(options, samples[0])
    options.output.mkdir(parents=True, exist_ok=True)
    count = round((times[-1] + 2) * FPS)
    indexes = options.only or range(options.start, options.end if options.end is not None else count)
    start = time.perf_counter()
    for frame_index in indexes:
        seconds = min(frame_index / FPS, times[-1])
        tick = bisect.bisect_right(times, seconds) - 1
        next_tick = min(tick + 1, len(samples) - 1)
        current, following = samples[tick], samples[next_tick]
        amount = (seconds - times[tick]) * 2
        camera_at(camera, seconds)
        for i, (root, rotors, trail, marker) in enumerate(models):
            a, b = current["drones"][i], following["drones"][i]
            position = point(a).lerp(point(b), amount)
            root.location = position
            root.rotation_euler.z = mix(angles[i][max(0, tick - 1)], angles[i][tick], amount)
            active_time = min(seconds, rotor_stops[i])
            for j, rotor in enumerate(rotors):
                rotor.rotation_euler.z = (-1 if j % 2 else 1) * math.tau * 5.8 * active_time + j * 0.33
            marker.hide_render = not a["failed"]
            for child in marker.children:
                child.hide_render = marker.hide_render
            points = [point(sample["drones"][i]) for sample in samples[max(0, tick - 4):tick + 1]]
            points = [points[0]] * (5 - len(points)) + points + [position]
            for slot, p in zip(trail.data.splines[0].points, points):
                slot.co = (p.x, p.y, p.z + 0.13, 1)
            trail.hide_render = a["failed"] or a["state"] == "landed" or (points[-1] - points[0]).length < 0.2
        for task in current["tasks"]:
            face, strip, check = cells[task["id"]]
            done = task["status"] == "completed"
            owner = task["owner"]
            face.data.materials[0] = legend["done"] if done else legend["faces"][owner]
            strip.data.materials[0] = legend["done_ink"] if done else paint[owner]
            check.hide_render = not done
        scene.render.filepath = str((options.output / f"scene_{frame_index:04d}.png").resolve())
        bpy.ops.render.render(write_still=True)
        print(f"Replay frame {frame_index:04d} | elapsed {time.perf_counter() - start:.2f} s", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--only", type=int, nargs="+")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--end", type=int)
    render(parser.parse_args(sys.argv[sys.argv.index("--") + 1:]))


if __name__ == "__main__":
    main()
