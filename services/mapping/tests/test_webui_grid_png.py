"""Both live ROS grids and checkpoint previews use the same pixel convention."""
from array import array
from io import BytesIO
from types import SimpleNamespace as NS

import numpy as np
from PIL import Image

from mapping_rbnx.webui import _grid_to_png


def test_grid_png_matches_scalar_palette_and_world_orientation():
    # Keep the grid above the WebUI's small-image scaling threshold.
    row = [-1, *range(101)] * 4
    cells = row + row[::-1]
    info = NS(width=len(row), height=2, resolution=0.05,
              origin=NS(position=NS(x=0, y=0)))
    expected = bytes(128 if v < 0 else 255 - int(v * 255 / 100)
                     for v in row[::-1] + row for _ in range(3))
    for data in (array("b", cells), np.asarray(cells, dtype=np.int8), cells):
        with Image.open(BytesIO(_grid_to_png(NS(info=info, data=data)))) as image:
            assert image.mode == "RGB"
            assert image.size == (len(row), 2)
            assert image.tobytes() == expected
