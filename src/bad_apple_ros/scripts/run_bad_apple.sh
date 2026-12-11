#!/usr/bin/env bash
# Run the Bad Apple!! ROS 2 demo inside its own Docker container.
#
#   ./run_bad_apple.sh          # robot arm + control room dashboard
#   ./run_bad_apple.sh --audio  # also start the audio player
#   ./run_bad_apple.sh --rviz   # additionally open the RViz 3D view
#   ./run_bad_apple.sh --ascii  # additionally show the classic ASCII art
#
# The dashboard is plain text with ANSI escapes, so the demo also works when
# it is not started from a terminal (no pseudo TTY is used).
#
# With --audio the sound is played on the HOST side: a tiny HTTP bridge
# (scripts/host_audio.py) runs on the host and the ROS node inside the
# container only sends it "play" / "stop" commands.  That keeps the host's
# audio server (PipeWire / PulseAudio) in charge of the sound card.
#
# With --rviz the 3D view is opened on the display of the host.  It is opt-in
# on purpose: without the flag no window ever appears on the desktop.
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
BRIDGE_PORT_START="${BAD_APPLE_BRIDGE_PORT:-8765}"

WITH_AUDIO=0
WITH_RVIZ=0
WITH_ASCII=0
for arg in "$@"; do
  case "${arg}" in
    --audio) WITH_AUDIO=1 ;;
    --rviz) WITH_RVIZ=1 ;;
    --ascii) WITH_ASCII=1 ;;
    -h|--help)
      sed -n '2,20p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

cd "${PROJECT_DIR}"

# ---------------------------------------------------------------------------
# X11 setup for the optional 3D view
# ---------------------------------------------------------------------------
# The container connects to the X socket of the host.  On a Wayland session
# the Xwayland server keeps its authority file in the runtime directory, so
# that file is mounted into the container and passed through XAUTHORITY.
DISPLAY_VALUE="${DISPLAY:-}"
XAUTH_VALUE="${XAUTHORITY:-}"
if [[ "${WITH_RVIZ}" -eq 1 ]]; then
  if [[ -z "${DISPLAY_VALUE}" ]]; then
    echo "error: --rviz needs a DISPLAY on the host" >&2
    exit 1
  fi
  if [[ -z "${XAUTH_VALUE}" && -d "/run/user/${UID}" ]]; then
    # Xwayland (GNOME / Mutter) creates a per session authority file.
    for candidate in /run/user/"${UID}"/.mutter-Xwaylandauth.* \
                     /run/user/"${UID}"/.Xauthority; do
      if [[ -r "${candidate}" ]]; then
        XAUTH_VALUE="${candidate}"
        break
      fi
    done
  fi
  if [[ -z "${XAUTH_VALUE}" ]]; then
    echo "warning: no Xauthority file found, the 3D view may not open" >&2
  fi
fi

# ---------------------------------------------------------------------------
# Terminal size
# ---------------------------------------------------------------------------
# The terminal size is passed into the container explicitly, because the
# container side cannot query it when it runs without a pseudo TTY.
TERM_COLS=""
TERM_LINES=""
if [[ -r /dev/tty ]]; then
  TERM_SIZE="$(stty size < /dev/tty 2>/dev/null || true)"
  TERM_COLS="${TERM_SIZE%% *}"
  TERM_LINES="${TERM_SIZE##* }"
fi
EXEC_ENV=()
if [[ -n "${TERM_COLS}" ]]; then
  EXEC_ENV=(-e "COLUMNS=${TERM_COLS}" -e "LINES=${TERM_LINES}")
fi
if [[ "${WITH_RVIZ}" -eq 1 ]]; then
  EXEC_ENV+=(-e "DISPLAY=${DISPLAY_VALUE}" -e "XAUTHORITY=${XAUTH_VALUE}")
fi

# Kill the ROS nodes of an earlier session inside the container.
#
# NOTE: the names are written as "bad_apple""_node" so that the pattern
# does not match this very command line.
cleanup_nodes() {
  docker compose -f "${COMPOSE_FILE}" exec -T ros2-dev bash -lc '
    for name in bad_apple""_node bad_apple""_ascii bad_apple""_audio \
                bad_apple""_arm bad_apple""_dashboard \
                bad_apple.launch"".py; do
      pkill -TERM -f "$name" 2>/dev/null || true
    done
    # RViz is started by the launch file with our config; killing the launch
    # process does not always reach Qt, so close it explicitly.
    pkill -TERM -f 'rviz""2.*bad_apple' 2>/dev/null || true
    exit 0
  ' >/dev/null 2>&1 || true
}

# Build the container image once.
if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
  echo "building ${IMAGE} ..."
  docker compose -f "${COMPOSE_FILE}" build ros2-dev
fi

# Make sure the package is built.
docker compose -f "${COMPOSE_FILE}" run --rm --no-deps -T ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'

# Pre-flight cleanup:
#
# 1) Remove the container of an older version of this repository, which used
#    the fixed name "bad-apple-ros".  With that name still taken, "up" fails
#    with "Conflict. The container name ... is already in use".
# 2) Recreate our own container so that a half dead one cannot block us.
docker rm -f bad-apple-ros >/dev/null 2>&1 || true
docker compose -f "${COMPOSE_FILE}" rm -sf ros2-dev >/dev/null 2>&1 || true

docker compose -f "${COMPOSE_FILE}" up -d ros2-dev

# Clean up nodes that are still running from an earlier session (the
# container keeps running between the demos, so a crashed session could
# leave a second video publisher or audio player behind).
cleanup_nodes

EXEC_PID=""
cleanup() {
  cleanup_nodes
  if [[ -n "${BRIDGE_URL:-}" ]]; then
    # Stop the playback before the bridge goes away.
    python3 -c "
import urllib.request
try:
    urllib.request.urlopen('${BRIDGE_URL}/stop', data=b'', timeout=2)
except Exception:
    pass
" 2>/dev/null || true
  fi
  if [[ -n "${BRIDGE_PID:-}" ]]; then
    kill "${BRIDGE_PID}" 2>/dev/null || true
  fi
  if [[ -n "${EXEC_PID}" ]]; then
    kill "${EXEC_PID}" 2>/dev/null || true
  fi
}

# The launch arguments of the ROS 2 demo.
LAUNCH_ARGS="rviz:=$([[ "${WITH_RVIZ}" -eq 1 ]] && echo true || echo false)"
LAUNCH_ARGS="${LAUNCH_ARGS} ascii:=$([[ "${WITH_ASCII}" -eq 1 ]] && echo true || echo false)"

if [[ "${WITH_AUDIO}" -eq 1 ]]; then
  # The bridge plays the audio on the host, so it needs the audio file.
  if [[ ! -f "${AUDIO_FILE}" ]]; then
    echo "audio file not found: ${AUDIO_FILE}" >&2
    echo "run ${SCRIPT_DIR}/fetch_media.sh first" >&2
    exit 1
  fi

  # Pick a free port (an earlier session may still hold the default one).
  BRIDGE_PORT=""
  for candidate in $(seq "$((BRIDGE_PORT_START))" "$((BRIDGE_PORT_START + 20))"); do
    if python3 -c "
import socket, sys
s = socket.socket()
try:
    s.bind(('127.0.0.1', int(sys.argv[1])))
finally:
    s.close()
" "${candidate}" 2>/dev/null; then
      BRIDGE_PORT="${candidate}"
      break
    fi
  done
  if [[ -z "${BRIDGE_PORT}" ]]; then
    echo "error: no free port for the audio bridge" >&2
    exit 1
  fi
  BRIDGE_URL="http://127.0.0.1:${BRIDGE_PORT}"

  python3 "${SCRIPT_DIR}/host_audio.py" \
      --audio "${AUDIO_FILE}" --port "${BRIDGE_PORT}" &
  BRIDGE_PID=$!
  trap cleanup EXIT
  trap 'cleanup; exit 130' INT TERM

  # Wait until the bridge is up (and give up if it died).
  for _ in $(seq 1 40); do
    if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
      echo "error: the audio bridge failed to start" >&2
      exit 1
    fi
    if python3 -c "
import urllib.request
urllib.request.urlopen('${BRIDGE_URL}/ping', timeout=0.5)
" 2>/dev/null; then
      break
    fi
    sleep 0.2
  done

  # Run the compose exec in the background so that the trap above can react
  # to Ctrl-C immediately.
  #
  # "-T" (no pseudo TTY) is used on purpose: the dashboard is plain text
  # with ANSI escapes, so it renders fine in a pipe, and the exec works
  # even when the script is not started from a terminal.  Without it,
  # docker aborts with "cannot attach stdin to a TTY-enabled container
  # because stdin is not a terminal".
  docker compose -f "${COMPOSE_FILE}" exec -T "${EXEC_ENV[@]}" ros2-dev bash -lc "
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    # Run the node script directly so that the pid is the node itself and the
    # trap below can reliably clean it up.
    /workspace/ros2_ws/install/bad_apple_ros/lib/bad_apple_ros/bad_apple_audio --ros-args -p bridge_url:=${BRIDGE_URL} &
    AUDIO_PID=\$!
    trap 'kill -TERM \${AUDIO_PID} 2>/dev/null' EXIT INT TERM
    sleep 1
    ros2 launch bad_apple_ros bad_apple.launch.py ${LAUNCH_ARGS}
  " &
  EXEC_PID=$!
  wait "${EXEC_PID}" || true
else
  trap cleanup EXIT
  trap 'cleanup; exit 130' INT TERM

  docker compose -f "${COMPOSE_FILE}" exec -T "${EXEC_ENV[@]}" ros2-dev bash -lc "
    source /opt/ros/lyrical/setup.bash
    source /workspace/ros2_ws/install/setup.bash
    ros2 launch bad_apple_ros bad_apple.launch.py ${LAUNCH_ARGS}
  " &
  EXEC_PID=$!
  wait "${EXEC_PID}" || true
fi
