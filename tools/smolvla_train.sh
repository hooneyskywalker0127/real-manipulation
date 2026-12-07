#!/bin/bash
# SmolVLA fine-tune on a LeRobot dataset recorded from the AI Worker (SG2).
# Not run yet: image keys / state dim must be checked against the real dataset first (see docs/teleop_data_plan.md).
# usage: DATASET=<hf_user>/<name> [ROOT=/path/to/dataset] [STEPS=20000] [BS=32] bash tools/smolvla_train.sh
R=/mnt/data2/real-manipulation
DATASET=${DATASET:?DATASET=<hf_user>/<name>}
NAME=${NAME:-smolvla_$(date +%m%d_%H%M)}
# SmolVLA reads camera1..3; map 3 of the 4 SG2 cameras (head-left + 2 wrists). Edit after checking meta/info.json.
MAP='{"observation.images.cam_head":"observation.images.camera1","observation.images.cam_wrist_left":"observation.images.camera2","observation.images.cam_wrist_right":"observation.images.camera3"}'
source ~/miniconda3/etc/profile.d/conda.sh && conda activate $R/envs/lerobot
cd $R/lerobot
lerobot-train \
  --policy.type=smolvla --policy.pretrained_path=lerobot/smolvla_base \
  --dataset.repo_id=$DATASET ${ROOT:+--dataset.root=$ROOT} \
  --rename_map="$MAP" \
  --policy.freeze_vision_encoder=true --policy.train_expert_only=true \
  --batch_size=${BS:-32} --steps=${STEPS:-20000} \
  --output_dir=$R/outputs/$NAME --job_name=$NAME \
  --policy.device=cuda --wandb.enable=false --policy.push_to_hub=false
