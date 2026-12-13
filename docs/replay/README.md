# Seed 42 replay

The replay uses the `crash` bag from the successful Jazzy seed-42 job in [CI run 49129442910](https://github.com/SungHyunC/fieldfleet-scenarios/actions/runs/49129442910/job/151128821102), built from commit [`054996b`](https://github.com/SungHyunC/fieldfleet-scenarios/commit/054996b70617ff96b5a59f7643ba1c70e8965d81). The `fieldfleet-seed-42` artifact has ID `16682647042` and archive SHA-256 `dd5a5f40034077b168e42ad2fea3c447f637208cad28606a28350b8c79bb5eb6`. The selected bag is `results/seed-42/bags/crash/crash_0.db3`.

| Input | SHA-256 |
| --- | --- |
| SQLite3 bag file | `b64eb8164c0d5f6291c57b85f8c0a2a274879c94017bb9a77d36f9a536c90481` |
| `/fieldfleet/frames` CDR stream | `d4d1919f5a4980652ce33fafa75fac0fd5c3dfbdfb9e1b57aaa40897bf06bb9f` |

The stream digest covers each message in order. For each message, it includes the signed timestamp and unsigned byte length in big-endian 64-bit form, followed by the serialized bytes. [`export_frames.py`](export_frames.py) checks the digest and decodes the CDR strings directly from SQLite3.

Blender keeps one scene unit per recorded metre on all axes. Vehicle origins are interpolated linearly between the 67 recorded samples. The film holds ownership, state, counts and sampled separation until the next sample. Tile positions, no-fly bounds, and pad centers come from the recording. The original airframes, scale, attitude, rotor speed, terrain finish and fault marker are illustrative. The simulator freezes drone 1 at its last pose, 8 m above ground. The separation shown is the recorded frame value, which excludes failed drones after the crash, and the run minimum is 4.0 m.

At 10.0 s, drone 1 fails with 3 of 9 cells surveyed. Drone 0 takes over tasks 1, 4, and 7. The fleet reaches 9 of 9 at 17.5 s. Drone 0 lands at 23.5 s and drone 2 lands at 33.0 s. The final state holds on screen for two seconds.

## Re-render

Use Blender 5.2, FFmpeg with `libx264` and `libwebp_anim`, and Python 3 with Pillow. Supply regular and bold sans-serif font files available on your machine. The published labels use Segoe UI. Run these commands from the repository root, with `blender` on your path.

```bash
out=results/replay
mkdir -p "$out"
gh run download 49129442910 -R SungHyunC/fieldfleet-scenarios -n fieldfleet-seed-42 -D "$out/ci"
bag="$out/ci/results/seed-42/bags/crash/crash_0.db3"
python docs/replay/export_frames.py "$bag" "$out/frames.json"

# Render selected frames first. Omit --only and use a fresh directory for the full sequence.
blender -b -t 6 --python-exit-code 1 --python docs/replay/render_scene.py -- \
  "$out/frames.json" "$out/previews" --only 0 300 525 1000
blender -b -t 6 --python-exit-code 1 --python docs/replay/render_scene.py -- \
  "$out/frames.json" "$out/render"

python docs/replay/finish_replay.py "$out/frames.json" "$out/render" "$out/overlay" \
  --regular "$REGULAR_FONT" --bold "$BOLD_FONT" --sheet "$out/contact.jpg"
ffmpeg -framerate 30 -i "$out/overlay/replay_%04d.png" \
  -c:v libx264 -preset fast -crf 17 -pix_fmt yuv420p -movflags +faststart \
  "$out/fieldfleet-seed42-replay.mp4"
ffmpeg -i "$out/fieldfleet-seed42-replay.mp4" -vf 'fps=12,scale=864:486:flags=lanczos' \
  -c:v libwebp_anim -quality 83 -compression_level 5 -loop 0 -an \
  "$out/fieldfleet-seed42-replay.webp"
```

After the CI artifact expires, regenerate the seed-42 bag using the repository's [Quick start](../../README.md#quick-start) at the recorded commit. Pass `--allow-rebuilt-db` to the exporter to permit a new SQLite3 container with the same verified CDR stream.
