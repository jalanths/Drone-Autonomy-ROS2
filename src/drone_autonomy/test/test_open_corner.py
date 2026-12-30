"""Geometry-only test poses. No Gazebo required."""
import numpy as np
import pytest

from test_phase2 import gate, incoming


@pytest.mark.parametrize("sign", [-1, 1])
def test_committed_wide_corner_finishes_checked_side(gate, sign):
    tr = incoming()
    tr.pos[:] = [4., 1.8 * sign]
    tr.radius = 1.85
    tr.surface = np.column_stack([np.full(30, 4.), sign * np.linspace(.3, 3.3, 30)])
    gate.points = tr.surface
    gate.tracks = [tr]
    start = gate.crossing_response()
    # Initial acquisition still requires a checked diagonal.
    np.testing.assert_allclose([start.linear.x, start.linear.y], [-.8, -.6*sign], atol=.01)
    gate.frames.append((10., tr.surface))
    step = gate.crossing_response()
    np.testing.assert_allclose([step.linear.x, step.linear.y], [0., -sign], atol=.01)
    # A new wall in the chosen side must withdraw the lateral command.
    gate.points = np.vstack((gate.points, [0., -1.5 * sign]))
    blocked = gate.crossing_response()
    assert blocked is None or blocked.linear.y * sign >= -1.e-6


def test_near_face_retains_diagonal(gate):
    tr = incoming()
    tr.pos[:] = [1.8, 1.8]
    tr.radius = 1.85
    tr.surface = np.column_stack([np.full(30, 1.8), np.linspace(.3, 3.3, 30)])
    gate.points = tr.surface
    gate.tracks = [tr]
    gate.crossing_response()
    gate.frames.append((10., tr.surface))
    step = gate.crossing_response()
    np.testing.assert_allclose([step.linear.x, step.linear.y], [-.8, -.6], atol=.01)
