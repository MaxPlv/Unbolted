#!/bin/bash
# Final render of vertical Shorts, one after another: frames (Cycles, 1080x1920), looped sound
# effects, captions, mp4.  Frames already on disk are kept, so an interrupted run can be restarted.
#
#   scripts/render_shorts.sh reassembly:88.95 engine:94.15 doors_roof:94.15
#
# name:seconds = the Short and where in the music track it starts.
# The reassembly Short is then cut into a seamless loop by scripts/shorts_loop.py (see there).
# RENDER_ONLY=1 stops after the frames; SAMPLES and MUSIC override the defaults.
set -u
cd "$(dirname "$0")/.."
MUSIC=${MUSIC:-audio/lyria/take1_measured_alignment.mp3}
SAMPLES=${SAMPLES:-64}
mkdir -p renders/shorts audio/shorts
for spec in "$@"; do
  name=${spec%%:*}
  at=${spec##*:}
  [ "$at" = "$name" ] && at=94.15
  echo "=== $name: render started $(date '+%H:%M:%S')"
  blender -b build/defender.blend --factory-startup -P scripts/shorts.py -- --short "$name" \
    --render cycles --samples "$SAMPLES" 2>&1 | grep -E "^\[shorts\]|Traceback|Error" | grep -v "Shadow buffer"
  n=$(ls "renders/shorts/$name" 2>/dev/null | grep -c '^f_')
  echo "=== $name: $n frames on disk $(date '+%H:%M:%S')"
  [ -n "${RENDER_ONLY:-}" ] && continue
  .venv/bin/python scripts/shorts_sound.py --labels "build/shorts/$name.json" --out "audio/shorts/${name}_sfx.wav" | tail -1
  python3 scripts/shorts_overlay.py --labels "build/shorts/$name.json" --frames "renders/shorts/$name" \
    --out "renders/shorts/$name.mp4" --sfx "audio/shorts/${name}_sfx.wav" --music "$MUSIC" --music-at "$at" | tail -2
done
echo "=== all done $(date '+%H:%M:%S')"
