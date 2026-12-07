#!/bin/bash
# Everything docs/run_modes.md (2. Jetson alone) tells you to copy to the robot, gathered in one folder, to rsync over at once:
#   bash tools/jetson_bundle.sh            builds $OUT (default ~/jetson_bundle), prints its size
#   DRY=1 bash tools/jetson_bundle.sh      only lists what would be copied
#   rsync -a ~/jetson_bundle/ <user>@<robot>:~/aiw/        then on the robot: see docs/run_modes.md, step 3-6
# The paths below are this PC's; GGX / G1 / CUROBO / CACHE override them.
set -euo pipefail
R=$(cd "$(dirname "$0")/.." && pwd)
GGX=${GGX:-$HOME/Projects/GraspGenX}; G1=${G1:-$HOME/Documents/GitHub/g1-factory-tidy}
CUROBO=${CUROBO:-$HOME/Projects/g1-dex3-tabletop/third_party/curobo}; CACHE=${CACHE:-$HOME/.cache}
OUT=${OUT:-$HOME/jetson_bundle}; RS="rsync -a --mkpath --info=stats0 ${DRY:+--dry-run -v}"
mkdir -p "$OUT"
$RS --exclude=work --exclude=logs --exclude=__pycache__ --exclude='assets/nvidia' --exclude='assets/*.usd*' \
    "$R/tools" "$R/config" "$R/docs" "$R/maps" "$R/assets" "$R"/AIW_*.txt "$OUT/real-manipulation/"
$RS --exclude=.git --exclude=__pycache__ "$GGX/" "$OUT/GraspGenX/"                       # code + gen/dis checkpoints (ext/)
$RS --exclude=__pycache__ "$G1/grasp/find_by_text.py" "$OUT/g1-factory-tidy/grasp/"
$RS --exclude=.git --exclude=__pycache__ "$CUROBO/" "$OUT/curobo/"
H=$CACHE/torch/hub                                                                       # C-RADIO v3-B + the repo torch.hub loads it with
$RS "$H/checkpoints/c-radio_v3-b_half.pth.tar" "$OUT/cache/torch/hub/checkpoints/"
$RS --exclude=.git "$H/NVlabs_RADIO_main" "$OUT/cache/torch/hub/"
M=$CACHE/huggingface/hub/models--apple--DFN5B-CLIP-ViT-H-14-378                            # the clip adaptor's text encoder
$RS -L --exclude=pytorch_model.bin "$M/snapshots/" "$OUT/cache/huggingface/hub/models--apple--DFN5B-CLIP-ViT-H-14-378/snapshots/"
du -sh "$OUT"/*
