#!/bin/bash
# Final render of question Shorts (scripts/why.py), one after another: Cycles 1080x1920, then words, voice,
# effects, music, mp4. Frames already on disk are kept, so an interrupted run can be restarted: delete
# renders/why/<car>_<short>/ first if the scene has changed since.
#
#   scripts/render_why.sh defender seats handbrake ball flaps
#
# SAMPLES (64) overrides the quality; RENDER_ONLY=1 stops after the frames.
set -u
cd "$(dirname "$0")/.."
car=$1
shift
mkdir -p renders/why build/why
for name in "$@"; do
  echo "=== $name: started $(date '+%H:%M:%S')"
  # a fresh Blender every 200 frames: a long loop of renders slowly eats memory
  for from in 1 201 401 601 801; do
    blender -b "build/$car.blend" --factory-startup -P scripts/why.py -- --car "$car" --short "$name" \
      --render cycles --samples "${SAMPLES:-64}" --frames "$from:$((from + 199))" 2>&1 \
      | grep -E "^\[why\] rendered|Traceback|Error" | grep -v "Shadow buffer"
  done
  echo "=== $name: $(ls "renders/why/${car}_$name" 2>/dev/null | grep -c '^f_') frames on disk $(date '+%H:%M:%S')"
  [ -n "${RENDER_ONLY:-}" ] && continue
  python3 scripts/why_overlay.py --car "$car" --short "$name" | grep "^\[why\]"
done
echo "=== all done $(date '+%H:%M:%S')"
