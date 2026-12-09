"""Shared helpers: asset lookup, ASCII conversion, media probing."""

import os

import numpy as np

# Characters ordered from darkest to brightest.  The terminal renders these as
# progressively denser blocks, which approximates a grayscale ramp well.
ASCII_RAMP = ' .:-=+*#%@'

# Alternative ramp with a wider dynamic range; useful when the source video
# is high contrast (the classic Bad Apple!! silhouette is).
ASCII_RAMP_BLOCKS = (
    ' .`^",:;Il!i~+_-?][}{1)(|\\/tfjrxnuvczXYUJCLQ0OZmwqpdbkhao*#MW&8%B@$'
)

def default_media_path():
    """Return the path to the bundled Bad Apple!! video."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('bad_apple_ros')
        return os.path.join(share, 'media', 'bad_apple.mp4')
    except Exception:
        # Fall back to the source tree layout when running uninstalled.
        here = os.path.dirname(os.path.abspath(__file__))
        candidate = os.path.join(here, '..', 'media', 'bad_apple.mp4')
        if os.path.exists(candidate):
            return os.path.normpath(candidate)
        return ''


def image_to_ascii(
    gray,
    width=100,
    height=None,
    invert=False,
    ramp=ASCII_RAMP,
):
    """Convert a grayscale image to a list of ASCII art lines.

    Terminal cells are roughly twice as tall as they are wide, so the default
    height is derived from the width to keep the aspect ratio intact.

    Args:
        gray: 2D uint8 numpy array.
        width: target character width.
        height: target character height; computed from aspect ratio if None.
        invert: swap bright/dark mapping (useful for light-on-dark themes).
        ramp: character ramp ordered darkest -> brightest.

    Returns:
        List of strings, one per output row.
    """
    import cv2

    if gray is None or gray.size == 0:
        return []

    if height is None:
        aspect = gray.shape[0] / float(gray.shape[1])
        height = max(1, int(round(width * aspect * 0.5)))

    resized = cv2.resize(gray, (width, height), interpolation=cv2.INTER_AREA)
    if invert:
        resized = 255 - resized

    norm = resized.astype(np.float32) / 255.0
    scale = len(ramp) - 1
    indices = np.clip((norm * scale).round().astype(np.int32), 0, scale)
    table = np.array([ord(c) for c in ramp], dtype=np.int32)
    chars = table[indices]
    return [''.join(chr(c) for c in row) for row in chars]


def probe_video(path):
    """Return (fps, frame_count, width, height) for a video file.

    Falls back to sane defaults when the video cannot be opened.
    """
    import cv2

    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        return 30.0, 0, 480, 360

    fps = cap.get(cv2.CAP_PROP_FPS)
    count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cap.release()

    if not fps or fps <= 0 or fps != fps:  # NaN / zero / invalid
        fps = 30.0
    return float(fps), count, width, height


def to_gray_message(frame_bgr):
    """Convert a BGR frame to an 8-bit grayscale numpy array."""
    import cv2

    if frame_bgr.ndim == 3:
        return cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    return frame_bgr
