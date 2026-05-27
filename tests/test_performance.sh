#!/bin/bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
export PERCEPTION_MODULE=body_pose
export PERCEPTION_NODE=body_pose_node
export PERCEPTION_PACKAGES=body_pose
export PERCEPTION_CONFIG_REL=config/yolov8_pose.yaml
export PERCEPTION_TOPIC=/perception/body_poses
export PERCEPTION_IMAGE_TOPIC=/test/image_raw
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${SCRIPT_DIR}/vision_performance.sh"
