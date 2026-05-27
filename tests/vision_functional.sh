#!/bin/bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Functional PR test for vision-style perception nodes.
# Required env: PERCEPTION_MODULE, PERCEPTION_NODE, PERCEPTION_PACKAGES,
#               PERCEPTION_TOPIC, PERCEPTION_CONFIG_REL

set -eo pipefail

: "${PERCEPTION_MODULE:?}"
: "${PERCEPTION_NODE:?}"
: "${PERCEPTION_PACKAGES:?}"
: "${PERCEPTION_TOPIC:?}"
: "${PERCEPTION_CONFIG_REL:?}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common_test_utils.sh"

echo "=== ${PERCEPTION_MODULE} Functional Test ==="

NODE_PID=""
PUB_PID=""
cleanup_test_processes() {
  stop_node_gracefully "${PUB_PID}"
  PUB_PID=""
  stop_node_gracefully "${NODE_PID}"
  NODE_PID=""
}
trap cleanup_test_processes EXIT INT TERM

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common_setup.sh"

TEST_INVALID="${SCRIPT_DIR}/test_config_invalid.yaml"
PKG_CONFIG="$(pkg_share_config "${PERCEPTION_MODULE}" "${PERCEPTION_CONFIG_REL}")"
ABS_VALID="${SCRIPT_DIR}/test_config_valid.yaml"

echo "Test 1: missing model in config (expect node error)"
assert_node_fails_with_error \
  "ros2 run ${PERCEPTION_MODULE} ${PERCEPTION_NODE} --ros-args \
    -p config_path:=${ABS_VALID} \
    -p use_camera:=false \
    -p lazy_load:=false" \
  "VisionService::Create failed|Failed to load|runtime_error|Exception"

echo "Test 2: invalid yaml config (expect node error)"
assert_node_fails_with_error \
  "ros2 run ${PERCEPTION_MODULE} ${PERCEPTION_NODE} --ros-args \
    -p config_path:=${TEST_INVALID} \
    -p use_camera:=false \
    -p lazy_load:=false" \
  "YAML|parse|Failed|VisionService::Create failed|runtime_error|Exception"

echo "Test 3: lazy_load node starts and advertises topics"
ros2 run "${PERCEPTION_MODULE}" "${PERCEPTION_NODE}" --ros-args \
  -p "config_path:=${PKG_CONFIG}" \
  -p lazy_load:=true \
  -p use_camera:=false &
NODE_PID=$!
sleep 3

assert_node_starts "${PERCEPTION_NODE}"
assert_topic_exists "${PERCEPTION_TOPIC}"

stop_node_gracefully "${NODE_PID}"
NODE_PID=""

if [ -f "${PKG_CONFIG}" ]; then
  MODEL_PATH="$(grep '^model_path:' "${PKG_CONFIG}" | head -1 | sed 's/^model_path:[[:space:]]*//')"
  MODEL_PATH="${MODEL_PATH//\"/}"
  MODEL_PATH="${MODEL_PATH//\'/}"
  MODEL_PATH="${MODEL_PATH/#\~/$HOME}"
  if [ -f "${MODEL_PATH}" ] && command -v python3 >/dev/null 2>&1; then
    echo "Test 4: topic data with mock image (model present)"
    ros2 run "${PERCEPTION_MODULE}" "${PERCEPTION_NODE}" --ros-args \
      -p "config_path:=${PKG_CONFIG}" \
      -p use_camera:=false \
      -p lazy_load:=false \
      -p image_topic:=/test/image_raw &
    NODE_PID=$!
    sleep 5

    python3 "${SCRIPT_DIR}/publish_test_image.py" --topic /test/image_raw --count 30 &
    PUB_PID=$!
    sleep 2

    set +e
    timeout 25s ros2 topic echo "${PERCEPTION_TOPIC}" --once >"${TMPDIR:-/tmp}/perception_topic_echo.txt" 2>/dev/null
    ECHO_RC=$?
    set -e

    # Let publisher finish cleanly (avoid rcl context errors in log).
    wait "${PUB_PID}" 2>/dev/null || stop_node_gracefully "${PUB_PID}"
    PUB_PID=""
    stop_node_gracefully "${NODE_PID}"
    NODE_PID=""
    if [ "${ECHO_RC}" -eq 0 ] && [ -s "${TMPDIR:-/tmp}/perception_topic_echo.txt" ]; then
      echo "PASS: received output on ${PERCEPTION_TOPIC}"
    else
      echo "FAIL: no output on ${PERCEPTION_TOPIC} (inference may be slow or publisher failed)" >&2
      exit 1
    fi
  else
    echo "SKIP Test 4: model or python3 not available for topic data check"
  fi
else
  echo "SKIP Test 4: package config not found at ${PKG_CONFIG}"
fi

echo "=== ${PERCEPTION_MODULE} functional tests passed ==="
