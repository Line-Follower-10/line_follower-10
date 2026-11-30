import math
import xml.etree.ElementTree as ET

import pytest

from line_follower.track_generator import (
    TRACK_NAMES, make_strokes, track_info, world_sdf)


@pytest.mark.parametrize('name', TRACK_NAMES)
def test_track_is_closed_and_starts_at_origin_facing_x(name):
    strokes = make_strokes(name)
    first, last = strokes[0][0], strokes[-1][-1]
    assert math.dist(first, (0.0, 0.0)) < 1e-6
    assert math.dist(first, last) < 1e-3
    p, q = strokes[0][0], strokes[0][1]
    assert abs(math.atan2(q[1] - p[1], q[0] - p[0])) < 0.1


@pytest.mark.parametrize('name', TRACK_NAMES)
def test_smooth_curves_are_not_too_tight(name):
    assert track_info(make_strokes(name))['min_radius_m'] >= 0.25


@pytest.mark.parametrize('name', TRACK_NAMES)
def test_world_is_valid_sdf_xml(name):
    root = ET.fromstring(world_sdf(name))
    assert root.tag == 'sdf'
    assert len(root.findall('.//model')) == 2
