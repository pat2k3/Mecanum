#!/usr/bin/env bash


WS="$HOME/ws_mecanum_bot"
TEST_NAME="${1:-straight}"
SERIAL_PORT="${SERIAL_PORT:-/dev/ttyACM0}"

BAG_DIR="$WS/imu_tests/bag_with_imu_${TEST_NAME}"
LOG_DIR="$WS/imu_tests/logs"

mkdir -p "$WS/imu_tests" "$LOG_DIR"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u
PIDS=()
BAG_PID=""
CLEANED=0

safe_move_old_bag() {
  if [[ "$BAG_DIR" != "$WS/imu_tests/bag_with_imu_"* ]]; then
    echo "[WITH_IMU_TEST] Refusing unsafe BAG_DIR: $BAG_DIR"
    exit 1
  fi

  if [ -d "$BAG_DIR" ]; then
    BACKUP="${BAG_DIR}_old_$(date +%Y%m%d_%H%M%S)"
    echo "[WITH_IMU_TEST] Existing bag found. Moving to: $BACKUP"
    mv "$BAG_DIR" "$BACKUP"
  fi
}

wait_topic_msg() {
  local topic="$1"
  local timeout_sec="${2:-50}"
  local start
  start=$(date +%s)

  echo "[WITH_IMU_TEST] Waiting for topic data: $topic"

  while true; do
    if timeout 2 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
      echo "[WITH_IMU_TEST] OK: $topic has data"
      return 0
    fi

    local now
    now=$(date +%s)
    if [ $((now - start)) -ge "$timeout_sec" ]; then
      echo "[WITH_IMU_TEST] ERROR: Timeout waiting for $topic"
      return 1
    fi

    sleep 1
  done
}

stop_pid_gracefully() {
  local pid="$1"
  local label="$2"

  if [ -z "$pid" ]; then
    return
  fi

  if ! kill -0 "$pid" 2>/dev/null; then
    return
  fi

  echo "[WITH_IMU_TEST] Stopping $label pid=$pid"
  kill -INT "$pid" 2>/dev/null || true

  for i in {1..15}; do
    if ! kill -0 "$pid" 2>/dev/null; then
      return
    fi
    sleep 1
  done

  if kill -0 "$pid" 2>/dev/null; then
    echo "[WITH_IMU_TEST] $label still running, sending TERM..."
    kill -TERM "$pid" 2>/dev/null || true
    sleep 2
  fi

  if kill -0 "$pid" 2>/dev/null; then
    echo "[WITH_IMU_TEST] $label still stuck, killing..."
    kill -9 "$pid" 2>/dev/null || true
  fi
}

cleanup() {
  if [ "$CLEANED" -eq 1 ]; then
    return
  fi
  CLEANED=1

  echo ""
  echo "[WITH_IMU_TEST] Stopping record and ROS nodes..."

  stop_pid_gracefully "$BAG_PID" "rosbag"

  for pid in "${PIDS[@]}"; do
    stop_pid_gracefully "$pid" "ros node"
  done

  echo "[WITH_IMU_TEST] Reindex/check bag..."
  ros2 bag reindex "$BAG_DIR" >/dev/null 2>&1 || true
  ros2 bag info "$BAG_DIR" || true

  stty sane 2>/dev/null || true

  echo "[WITH_IMU_TEST] Cleanup done."
}

trap cleanup EXIT INT TERM

echo "[WITH_IMU_TEST] Test name: $TEST_NAME"
echo "[WITH_IMU_TEST] Bag dir: $BAG_DIR"

safe_move_old_bag

echo ""
echo "============================================================"
echo "[WITH_IMU_TEST] IMPORTANT"
echo "Keep robot completely still during IMU gyro calibration."
echo "============================================================"
echo ""

echo "[WITH_IMU_TEST] Starting base_bringup with controller TF disabled..."
ros2 launch mecanum_bot_bringup base_bringup.launch.py \
  serial_port:="$SERIAL_PORT" \
  cmd_vel_topic:=/cmd_vel \
  publish_tf:=false \
  > "$LOG_DIR/with_imu_${TEST_NAME}_base.log" 2>&1 &
PIDS+=("$!")

wait_topic_msg /wheel/odometry 40 || exit 1

echo "[WITH_IMU_TEST] Starting IMU node..."
ros2 launch mecanum_bot_bringup imu.launch.py \
  > "$LOG_DIR/with_imu_${TEST_NAME}_imu.log" 2>&1 &
PIDS+=("$!")

wait_topic_msg /imu/data 50 || exit 1

echo "[WITH_IMU_TEST] Starting EKF..."
ros2 launch mecanum_bot_bringup ekf.launch.py \
  > "$LOG_DIR/with_imu_${TEST_NAME}_ekf.log" 2>&1 &
PIDS+=("$!")

wait_topic_msg /odometry/filtered 50 || exit 1

echo "[WITH_IMU_TEST] Starting rosbag record..."
ros2 bag record --storage mcap -o "$BAG_DIR" \
  /wheel/odometry \
  /odometry/filtered \
  /imu/data \
  /cmd_vel \
  /tf \
  /tf_static \
  > "$LOG_DIR/with_imu_${TEST_NAME}_bag.log" 2>&1 &
BAG_PID="$!"

sleep 2

echo ""
echo "============================================================"
echo "[WITH_IMU_TEST] RECORDING STARTED"
echo "Mode: WITH IMU fusion EKF"
echo "Bag:  $BAG_DIR"
echo ""
echo "Teleop will open below."
echo "Drive your test path: $TEST_NAME"
echo ""
echo "Controls:"
echo "  i = forward"
echo "  k = stop"
echo "  j = turn left"
echo "  l = turn right"
echo ""
echo "When finished, press Ctrl+C ONCE."
echo "Then wait until bag info appears."
echo "============================================================"
echo ""

ros2 run teleop_twist_keyboard teleop_twist_keyboard || true
