"""Tests for the Bad Apple!! ROS 2 package."""

import numpy as np
import pytest

from bad_apple_ros.common import (
    ASCII_RAMP,
    ASCII_RAMP_BLOCKS,
    image_to_ascii,
    probe_video,
    to_gray_message,
)


def test_image_to_ascii_dimensions():
    """The rendered art has the requested width and an aspect-correct height."""
    gray = np.zeros((360, 480), dtype=np.uint8)
    lines = image_to_ascii(gray, width=80)
    assert len(lines) == 30  # 80 * (360/480) * 0.5
    assert all(len(line) == 80 for line in lines)


def test_image_to_ascii_explicit_height():
    """An explicit height overrides the aspect-derived one."""
    gray = np.zeros((100, 100), dtype=np.uint8)
    lines = image_to_ascii(gray, width=40, height=10)
    assert len(lines) == 10
    assert all(len(line) == 40 for line in lines)


def test_image_to_ascii_brightness_mapping():
    """Dark pixels map to the first ramp character, bright ones to the last."""
    gray = np.zeros((10, 10), dtype=np.uint8)
    dark = image_to_ascii(gray, width=5, height=1)[0]
    assert set(dark) == {ASCII_RAMP[0]}

    gray[:] = 255
    bright = image_to_ascii(gray, width=5, height=1)[0]
    assert set(bright) == {ASCII_RAMP[-1]}


def test_image_to_ascii_invert():
    """Inverting swaps the mapping of dark and bright pixels."""
    gray = np.full((10, 10), 255, dtype=np.uint8)
    inverted = image_to_ascii(gray, width=5, height=1, invert=True)[0]
    assert set(inverted) == {ASCII_RAMP[0]}


def test_image_to_ascii_empty():
    """An empty image yields no lines instead of raising."""
    assert image_to_ascii(np.zeros((0, 0), dtype=np.uint8), width=10) == []


def test_custom_ramp():
    """A custom ramp is honoured."""
    gray = np.zeros((4, 4), dtype=np.uint8)
    lines = image_to_ascii(gray, width=4, height=1, ramp='X')
    assert lines == ['XXXX']


def test_ramps_are_ordered():
    """Both shipped ramps are non-empty and unique per character."""
    for ramp in (ASCII_RAMP, ASCII_RAMP_BLOCKS):
        assert ramp
        assert len(set(ramp)) == len(ramp)


def test_to_gray_message():
    """A colour frame is converted to a single channel."""
    frame = np.zeros((4, 4, 3), dtype=np.uint8)
    assert to_gray_message(frame).shape == (4, 4)


def test_probe_video_missing_file():
    """Probing a missing file returns the fallback defaults."""
    fps, count, width, height = probe_video('/nonexistent/video.mp4')
    assert fps == 30.0
    assert count == 0
    assert width > 0 and height > 0


def test_probe_video_real_asset():
    """The bundled video (if present) is probed correctly."""
    import os

    from bad_apple_ros.common import default_media_path

    path = default_media_path()
    if not path or not os.path.exists(path):
        pytest.skip('bundled media is not available')

    fps, count, width, height = probe_video(path)
    assert fps > 0
    assert count > 0
    assert width > 0 and height > 0
