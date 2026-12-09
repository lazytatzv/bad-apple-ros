#!/usr/bin/env bash
# Run the Bad Apple!! demo inside the ROS 2 development container.
#
#   ./run_bad_apple.sh          # video + ASCII art (no audio)
#   ./run_bad_apple.sh --audio  # also start the audio player
#
# The ASCII art is rendered directly in this terminal, so run it in a real
# terminal (not through `docker compose run` without -t).
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
COMPOSE_FILE="${WORKSPACE_DIR}/compose.yaml"
COMPOSE_OVERRIDE="${WORKSPACE_DIR}/compose.bad_apple.yaml"

WITH_AUDIO=0
for arg in "$@"; do
  case "${arg}" in
    --audio) WITH_AUDIO=1 ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

cd "${WORKSPACE_DIR}"

# Make sure the package is built.
docker compose -f "${COMPOSE_FILE}" run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'

# Make sure ffplay is available inside the container for the audio player.
if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  docker compose -f "${COMPOSE_FILE}" run --rm --no-deps --user root ros2-dev bash -lc '
    if ! command -v ffplay >/dev/null 2>&1; then
      apt-get update -qq >/dev/null 2>&1
      apt-get install -y --no-install-recommends ffmpeg >/dev/null
    fi
  '
fi

if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" up -d zenoh-router ros2-dev
  exec docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" exec ros2-dev bash -lc '
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    ros2 run bad_apple_ros bad_apple_audio &
    sleep 1
    ros2 launch bad_apple_ros bad_apple.launch.py
  '
else
  docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" up -d zenoh-router ros2-dev
  exec docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" exec ros2-dev bash -lc '
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    ros2 launch bad_apple_ros bad_apple.launch.py
  '
fi
