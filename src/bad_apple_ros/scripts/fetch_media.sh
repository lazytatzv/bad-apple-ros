#!/usr/bin/env bash
# Fetch the Bad Apple!! media assets.
#
# The video is required by bad_apple_node; the audio is optional and is
# played on the host by bad_apple_audio.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
MEDIA_DIR="${PACKAGE_DIR}/media"
CACHE_DIR="${HOME}/.cache/bad_apple_ros"

VIDEO_URL="https://raw.githubusercontent.com/ShinniUwU/BadAppleKT/main/src/main/kotlin/bad_apple.mp4"
AUDIO_URL="https://raw.githubusercontent.com/ShinniUwU/BadAppleKT/main/src/main/kotlin/bad_apple.wav"

mkdir -p "${MEDIA_DIR}" "${CACHE_DIR}"

fetch() {
  local url="$1" dest="$2"
  if [[ -s "${dest}" ]]; then
    echo "already present: ${dest}"
    return 0
  fi
  echo "downloading ${url}"
  if command -v curl >/dev/null 2>&1; then
    curl --fail --location --silent --show-error --output "${dest}.part" "${url}"
  elif command -v wget >/dev/null 2>&1; then
    wget --quiet --output-document="${dest}.part" "${url}"
  else
    echo "error: neither curl nor wget is available" >&2
    return 1
  fi
  mv "${dest}.part" "${dest}"
  echo "saved: ${dest}"
}

fetch "${VIDEO_URL}" "${MEDIA_DIR}/bad_apple.mp4"
fetch "${AUDIO_URL}" "${CACHE_DIR}/bad_apple.wav"

echo
echo "done."
echo "  video: ${MEDIA_DIR}/bad_apple.mp4"
echo "  audio: ${CACHE_DIR}/bad_apple.wav"
