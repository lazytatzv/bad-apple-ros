#!/usr/bin/env bash
# Run the Bad Apple!! demo inside its own Docker container.
#
#   ./run_bad_apple.sh          # video + ASCII art (no audio)
#   ./run_bad_apple.sh --audio  # also start the audio player
#
# The ASCII art is rendered directly in this terminal, so run it in a real
# terminal (not through `docker compose run` without -t).
#
# With --audio the sound is played on the HOST side: a tiny HTTP bridge
# (scripts/host_audio.py) runs on the host and the ROS node inside the
# container only sends it "play" / "stop" commands.  That keeps the host's
# audio server (PipeWire / PulseAudio) in charge of the sound card.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# The package may live at any depth inside the workspace (e.g.
# <repo>/src/bad_apple_ros), so walk upwards until we find the directory
# that holds compose.yaml.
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
IMAGE="bad-apple-ros:latest"
AUDIO_FILE="${HOME}/.cache/bad_apple_ros/bad_apple.wav"
BRIDGE_PORT="${BAD_APPLE_BRIDGE_PORT:-8765}"
BRIDGE_URL="http://127.0.0.1:${BRIDGE_PORT}"

WITH_AUDIO=0
for arg in "$@"; do
  case "${arg}" in
    --audio) WITH_AUDIO=1 ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

cd "${PROJECT_DIR}"

# Build the container image once.
if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
  echo "building ${IMAGE} ..."
  docker compose -f "${COMPOSE_FILE}" build ros2-dev
fi

# Make sure the package is built.
docker compose -f "${COMPOSE_FILE}" run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'

docker compose -f "${COMPOSE_FILE}" up -d ros2-dev

if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  # The bridge plays the audio on the host, so it needs the audio file.
  if [[ ! -f "${AUDIO_FILE}" ]]; then
    echo "audio file not found: ${AUDIO_FILE}" >&2
    echo "run ${SCRIPT_DIR}/fetch_media.sh first" >&2
    exit 1
  fi

  python3 "${SCRIPT_DIR}/host_audio.py" \
      --audio "${AUDIO_FILE}" --port "${BRIDGE_PORT}" &
  BRIDGE_PID=$!
  cleanup_bridge() { kill "${BRIDGE_PID}" 2>/dev/null || true; }
  trap cleanup_bridge EXIT
  trap 'cleanup_bridge; exit 130' INT TERM

  # Wait until the bridge is up.
  for _ in $(seq 1 50); do
    if python3 -c "import urllib.request; urllib.request.urlopen('${BRIDGE_URL}/ping', timeout=1)" 2>/dev/null; then
      break
    fi
    sleep 0.2
  done

  docker compose -f "${COMPOSE_FILE}" exec ros2-dev bash -lc "
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    # Run the node script directly so that the pid is the node itself and the
    # trap below can reliably clean it up.
    /workspace/ros2_ws/install/bad_apple_ros/lib/bad_apple_ros/bad_apple_audio --ros-args -p bridge_url:=${BRIDGE_URL} &
    AUDIO_PID=\$!
    trap 'kill -TERM \${AUDIO_PID} 2>/dev/null' EXIT INT TERM
    sleep 1
    ros2 launch bad_apple_ros bad_apple.launch.py
  "
else
  exec docker compose -f "${COMPOSE_FILE}" exec ros2-dev bash -lc '
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    ros2 launch bad_apple_ros bad_apple.launch.py
  '
fi
