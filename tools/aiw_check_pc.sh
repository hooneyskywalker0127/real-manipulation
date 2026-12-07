#!/bin/bash
# This PC, before the robot is touched (AIW_현장_체크리스트.txt [1] and the remote part): everything the pipeline needs here.
# Moves nothing, needs no robot.   bash tools/aiw_check_pc.sh        (GGX / G1 / GG override the paths as in aiw_pick_place.sh)
set -uo pipefail
R=$(cd "$(dirname "$0")/.." && pwd)
GGX=${GGX:-/home/sehoon/Projects/GraspGenX}; G1=${G1:-/home/sehoon/Documents/GitHub/g1-factory-tidy}
GG=${GG:-/home/sehoon/miniconda3/envs/graspgenx/bin/python}
bad=0; ok() { echo "OK      $1"; }; no() { echo "MISSING $1"; bad=1; }
chk() { [ -e "$2" ] && ok "$1 $2" || no "$1 $2"; }
chk repo "$R/tools/aiw_pick_place.sh"; chk zed-config "$R/config/zed_depth.yaml"; chk nav-params "$R/config/nav2/navigation_real.yaml"
chk GraspGenX "$GGX"; chk gen-checkpoint "$GGX/ext/graspgenx_checkpoints/release/gen/epoch_736.pth"
chk dis-checkpoint "$GGX/ext/graspgenx_checkpoints/release/dis/epoch_1056.pth"; chk find_by_text "$G1/grasp/find_by_text.py"
chk c-radio ~/.cache/torch/hub/checkpoints/c-radio_v3-b_half.pth.tar; chk c-radio-repo ~/.cache/torch/hub/NVlabs_RADIO_main
chk clip-text-encoder ~/.cache/huggingface/hub/models--apple--DFN5B-CLIP-ViT-H-14-378
[ -x "$GG" ] && ok "python $GG" || no "python $GG (GG=<graspgenx env python>)"
[ -f /opt/ros/jazzy/setup.bash ] && ok "ROS 2 jazzy" || no "ROS 2 jazzy"
ls /opt/ros/jazzy/share/rmw_zenoh_cpp >/dev/null 2>&1 && ok "rmw_zenoh_cpp" || no "rmw_zenoh_cpp"
# the GPU must be free (other sessions use it): under 1 GiB in use
u=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits 2>/dev/null | head -1)
if [ -z "$u" ]; then no "nvidia-smi: no GPU"; elif [ "$u" -lt 1024 ]; then ok "GPU free ($u MiB used)"; else no "GPU busy ($u MiB used): $(nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader | tr '\n' ';')"; fi
# what the pipeline imports, in its own python
[ -x "$GG" ] && "$GG" -c "import torch,curobo,graspgenx,open_clip;print('OK      torch',torch.__version__,'cuda',torch.cuda.is_available(),'| curobo, graspgenx, open_clip')" 2>&1 | tail -1 | grep -q "^OK" \
  && ok "python imports: torch cuda curobo graspgenx open_clip" || no "python imports (torch / curobo / graspgenx / open_clip) in $GG"
# remote: Tailscale up, the robot's name in the list
if command -v tailscale >/dev/null; then tailscale status >/dev/null 2>&1 && ok "Tailscale: this PC $(tailscale ip -4 | head -1)" || no "Tailscale is not running"
  tailscale status 2>/dev/null | awk 'NR>1{print "        "$2, $1, ($5 ~ /offline/ ? "offline" : "online")}' | head -8
else no "tailscale not installed"; fi
free -g | awk '/Mem/{print "        RAM "$2" GiB, free "$7" GiB"}'; df -h "$R" | awk 'NR==2{print "        disk free "$4}'
[ $bad = 0 ] && echo "PC ready" || echo "fix the MISSING ones first"
