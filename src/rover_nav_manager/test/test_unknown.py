import io
from types import SimpleNamespace as NS

import pytest
from PIL import Image
from rover_nav_manager.unknown import Unknown

Y = 'image: a.png\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\nnegate: 0\n'


def png():
    im = Image.new('L', (4, 3), 254)
    im.putpixel((0, 2), 205)                                              # lowest row, left = costmap index 0
    im.putpixel((3, 0), 0)
    b = io.BytesIO()
    im.save(b, format='PNG')
    return b.getvalue()


def info(**k):
    return NS(**{'resolution': 0.05, 'width': 4, 'height': 3, 'origin': NS(position=NS(x=-1.0, y=2.0)), **k})


@pytest.mark.parametrize('cost,open_', [(-1, 0), (0, 1), (60, 1), (98, 1), (99, 0), (100, 0)])
def test_unknown_cell(cost, open_):
    assert Unknown(Y, png()).passable(info(), [cost] + [0] * 11) == open_


def test_other_grid_is_no_proof():
    u = Unknown(Y, png())
    assert u.passable(info(width=5), [-1] * 15) is None
    assert u.passable(info(origin=NS(position=NS(x=-0.9, y=2.0))), [-1] * 12) is None


def test_unreadable_raises():
    with pytest.raises(Exception):
        Unknown(Y, b'image')
