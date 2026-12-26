import math

import pytest

from dockgraph.transform import (
    Transform,
    frame_from_normal_up,
    from_rpy,
    normalize,
    rotation_angle,
)

H = math.pi / 2


def columns(R):
    return tuple(tuple(R[i][j] for i in range(3)) for j in range(3))


def test_compose_and_inverse():
    a = Transform(from_rpy(0.3, -0.7, 1.1), (1, 2, 3))
    b = Transform(from_rpy(-1.0, 0.2, 0.4), (-0.5, 0.1, 2))
    p = (0.7, -1.3, 0.2)
    ab = a @ b
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(ab.apply(p), a.apply(b.apply(p))))
    ident = a @ a.inverse()
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(ident.apply(p), p))
    assert all(math.isclose(x, 0, abs_tol=1e-12) for x in ident.t)


def test_rpy_order():
    # yaw 90 turns +x into +y
    R = from_rpy(0, 0, H)
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(Transform(R).rotate((1, 0, 0)), (0, 1, 0)))
    # pitch 90 turns +x into -z
    R = from_rpy(0, H, 0)
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(Transform(R).rotate((1, 0, 0)), (0, 0, -1)))
    # roll 90 turns +y into +z
    R = from_rpy(H, 0, 0)
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(Transform(R).rotate((0, 1, 0)), (0, 0, 1)))


def test_port_frame_axes():
    R = frame_from_normal_up((0, -2, 0), (0, 0, 5))
    x, y, z = columns(R)
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(x, (0, -1, 0)))
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(z, (0, 0, 1)))
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(y, (1, 0, 0)))


def test_up_is_made_perpendicular_to_normal():
    R = frame_from_normal_up((1, 0, 0), (1, 0, 1))
    x, y, z = columns(R)
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(z, (0, 0, 1)))


def test_up_parallel_to_normal_rejected():
    with pytest.raises(ValueError):
        frame_from_normal_up((0, 0, 1), (0, 0, -3))
    with pytest.raises(ValueError):
        normalize((0, 0, 0))


def test_rotation_angle():
    assert rotation_angle(from_rpy(0, 0, 0)) == pytest.approx(0)
    assert rotation_angle(from_rpy(0, 0, 1.2)) == pytest.approx(1.2)
    assert rotation_angle(from_rpy(math.pi, 0, 0)) == pytest.approx(math.pi)
