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

# The package may live at any depth inside the workspace (e.g.
# <repo>/ros2_ws/src/dev/bad_apple_ros), so walk upwards until we find the
# directory that holds compose.yaml.
find_project_root() {
  local dir="${SCRIPT_DIR}"
  while [[ "${dir}" != "/" ]]; do
    if [[ -f "${dir}/compose.yaml" ]]; then
      printf '%s\n' "${dir}"
      return 0
    fi
    dir="$(dirname -- "${dir}")"
  done
  echo "error: could not find compose.yaml above ${SCRIPT_DIR}" >&2
  return 1
}

PROJECT_DIR="$(find_project_root)"
COMPOSE_FILE="${PROJECT_DIR}/compose.yaml"
COMPOSE_OVERRIDE="${PROJECT_DIR}/compose.bad_apple.yaml"

WITH_AUDIO=0
for arg in "$@"; do
  case "${arg}" in
    --audio) WITH_AUDIO=1 ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

cd "${PROJECT_DIR}"

# Make sure the package is built.
docker compose -f "${COMPOSE_FILE}" run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'

# The Zenoh router sidecar is required by the default rmw_zenoh_cpp RMW.
docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" up -d zenoh-router ros2-dev

# Make sure ffmpeg is available inside the container for the audio player.
# It has to be installed into the *running* container, otherwise the package
# would be thrown away together with the temporary container.
if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" exec -u root ros2-dev bash -lc '
    if ! command -v ffmpeg >/dev/null 2>&1; then
      apt-get update -qq >/dev/null 2>&1
      apt-get install -y --no-install-recommends ffmpeg >/dev/null
    fi
  '
fi

if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  exec docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" exec ros2-dev bash -lc '
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    # Run the node script directly so that $$ is the node itself and the
    # trap below can reliably clean it up.
    /workspace/ros2_ws/install/bad_apple_ros/lib/bad_apple_ros/bad_apple_audio &
    AUDIO_PID=$!
    trap "kill -TERM ${AUDIO_PID} 2>/dev/null" EXIT INT TERM
    sleep 1
    ros2 launch bad_apple_ros bad_apple.launch.py
  '
else
  exec docker compose -f "${COMPOSE_FILE}" -f "${COMPOSE_OVERRIDE}" exec ros2-dev bash -lc '
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    ros2 launch bad_apple_ros bad_apple.launch.py
  '
fi
