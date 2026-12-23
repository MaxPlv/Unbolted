#!/bin/zsh
# The final render, in batches: Blender is restarted every BATCH frames so that its memory
# cannot creep up over the nine thousand frames. Frames that exist are skipped, so the script
# can be stopped and started again at any time.
#   [MODEL=build/<car>.blend LABELS=build/<car>_labels.json] scripts/render_final.sh [dir] [WxH] [samples] [batch]
cd "$(dirname "$0")/.."
DIR=${1:-renders/anim/final_1440}; RES=${2:-2560x1440}; SPP=${3:-24}; BATCH=${4:-400}
MODEL=${MODEL:-build/defender_v2.blend}; LABELS=${LABELS:-build/labels_v2.json}
TOTAL=$(python3 -c "import json; print(json.load(open('$LABELS'))['frames'])")
mkdir -p "$DIR"
while true; do
  have=$(ls "$DIR" | grep -c '^f_')
  [ "$have" -ge "$TOTAL" ] && { echo "[final] all $TOTAL frames rendered"; break; }
  echo "[final] $have of $TOTAL, next batch"
  /Applications/Blender.app/Contents/MacOS/Blender -b "$MODEL" --factory-startup -P scripts/animate.py -- \
    --out "" --labels "$LABELS" --render cycles --res "$RES" --samples "$SPP" --fmt jpg \
    --max-frames "$BATCH" --dir "$DIR" 2>&1 | grep -E "^\[animate\]|Error|Traceback|Saved"
  now=$(ls "$DIR" | grep -c '^f_')
  [ "$now" -le "$have" ] && { echo "[final] a batch rendered nothing, stopping"; exit 1; }
done
