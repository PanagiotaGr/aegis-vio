"""Software-only checks, not scientific sensor evidence."""
import numpy as np
import pytest

from research.map_integrity.tum_vi_replay import gray8


def test_fixed_intensity_conversion():
    image = np.zeros((512, 512), dtype=np.uint16)
    image[0, :3] = [255, 256, 65535]
    out = gray8(image)
    assert out.dtype == np.uint8
    assert out[0, :3].tolist() == [0, 1, 255]
    with pytest.raises(ValueError):
        gray8(out)
