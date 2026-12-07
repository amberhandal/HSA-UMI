"""restamp_image's colour step without ROS traffic: the blue channel scaled, clipped, per encoding."""

import numpy as np
import pytest

from hsa_ros2.restamp_image import scale_blue


def _frame(rgb):
    return np.tile(np.array(rgb, dtype=np.uint8), (2, 3, 1))


def test_scale_blue_on_rgb8_touches_only_the_third_channel():
    """Blue is channel 2 in rgb8; red and green are untouched."""
    out = np.frombuffer(scale_blue(_frame([100, 150, 80]).tobytes(), 2, 3, 'rgb8', 1.5), np.uint8).reshape(2, 3, 3)
    assert (out[..., 0] == 100).all() and (out[..., 1] == 150).all() and (out[..., 2] == 120).all()


def test_scale_blue_on_bgr8_scales_the_first_channel():
    """Blue is channel 0 in bgr8."""
    out = np.frombuffer(scale_blue(_frame([80, 150, 100]).tobytes(), 2, 3, 'bgr8', 1.5), np.uint8).reshape(2, 3, 3)
    assert (out[..., 0] == 120).all() and (out[..., 2] == 100).all()


def test_scale_blue_clips_at_255():
    """A bright blue saturates at 255 instead of wrapping around to dark."""
    out = np.frombuffer(scale_blue(_frame([0, 0, 200]).tobytes(), 2, 3, 'rgb8', 2.0), np.uint8)
    assert out.max() == 255


def test_scale_blue_refuses_other_encodings():
    """Only 3-channel rgb8 / bgr8 are known."""
    with pytest.raises(KeyError):
        scale_blue(bytes(6), 1, 2, 'mono8', 1.2)


def test_black_row_fraction_flags_a_truncated_frame():
    import numpy as np
    from hsa_ros2.restamp_image import black_row_fraction

    good = (np.random.rand(48, 64, 3) * 200 + 20).astype(np.uint8)
    assert black_row_fraction(good.tobytes(), 48, 64, 'rgb8') == 0.0
    bad = good.copy()
    bad[24:] = 0  # lower half black, as a truncated MJPEG decodes
    assert abs(black_row_fraction(bad.tobytes(), 48, 64, 'rgb8') - 0.5) < 0.2
    assert black_row_fraction(b'\x00' * 10, 48, 64, 'rgb8') == 0.0  # wrong size: not judged
