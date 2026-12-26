import math

import numpy as np
import pytest

from dockgraph import DockgraphError, assemble, parse
from dockgraph.assemble import joint_transform
from dockgraph.model import Port
from dockgraph.transform import Transform, from_rpy

from helpers import CUBE_PORTS, block, chain_of_cubes, close, close_mat, edited, example

H = math.pi / 2


def poses(data, **kw):
    return assemble(parse(data), **kw)


def test_two_cubes_in_a_row():
    a = poses(chain_of_cubes(2), origin="root")
    assert close(a.poses["m1"].t, (0.2, 0, 0))
    assert close_mat(a.poses["m1"].R, from_rpy(0, 0, 0))


def test_chain_with_root_at_the_end_goes_backwards():
    # connections are followed in both directions
    a = poses(chain_of_cubes(3), root="m2", origin="root")
    assert close(a.poses["m1"].t, (-0.2, 0, 0))
    assert close(a.poses["m0"].t, (-0.4, 0, 0))


def test_roll_90_about_the_docking_axis():
    a = poses(chain_of_cubes(2, [90]), origin="root")
    # +90 deg about +x: module y goes to root z, module z goes to root -y
    assert close_mat(a.poses["m1"].R, from_rpy(H, 0, 0))
    layout = a.layout()
    t = layout["thrusters"][1]
    assert close(t["position"], (0.2, -0.05, 0))
    assert close(t["direction"], (0, -1, 0))


def test_rolls_add_along_a_chain():
    a = poses(chain_of_cubes(4, [90, 90, 90]), origin="root")
    for i, angle in enumerate([0, 90, 180, 270]):
        assert close_mat(a.poses[f"m{i}"].R, from_rpy(math.radians(angle), 0, 0))
        assert close(a.poses[f"m{i}"].t, (0.2 * i, 0, 0))


def test_negative_roll():
    a = poses(chain_of_cubes(2, [-90]), origin="root")
    assert close_mat(a.poses["m1"].R, from_rpy(-H, 0, 0))


def side_port_assembly(roll=0):
    """A cube with a second cube docked on its top, rolled by roll degrees."""
    return {
        "types": {"cube": block(CUBE_PORTS)},
        "modules": {"base": "cube", "top": "cube"},
        "connections": [{"a": "base.pz", "b": "top.nz", "roll": roll}],
    }


def test_docking_on_the_top_face():
    a = poses(side_port_assembly(), origin="root")
    assert close(a.poses["top"].t, (0, 0, 0.2))
    assert close_mat(a.poses["top"].R, from_rpy(0, 0, 0))


def test_roll_on_the_top_face_turns_about_z():
    a = poses(side_port_assembly(90), origin="root")
    assert close_mat(a.poses["top"].R, from_rpy(0, 0, H))


def test_port_with_rpy_matches_normal_and_up():
    data = side_port_assembly(30)
    other = edited(data, lambda d: d["types"]["cube"]["ports"].update({
        # nz: outward normal -z, up +x. Rotating x to -z is a pitch of +90 deg.
        "nz": {"position": [0, 0, -0.1], "rpy": [0, H, 0]},
    }))
    data["types"]["cube"]["ports"]["nz"] = {"position": [0, 0, -0.1], "normal": [0, 0, -1], "up": [1, 0, 0]}
    a = poses(data, origin="root")
    b = poses(other, origin="root")
    assert close(a.poses["top"].t, b.poses["top"].t)
    assert close_mat(a.poses["top"].R, b.poses["top"].R)


def test_up_reference_sets_the_roll_zero():
    # port up along +y instead of +z: roll zero now lines the child up differently
    data = chain_of_cubes(2)
    data["types"]["cube"]["ports"]["px"]["up"] = [0, 1, 0]
    a = poses(data, origin="root")
    assert close_mat(a.poses["m1"].R, from_rpy(-H, 0, 0))


def random_rotation(rng):
    q = rng.normal(size=4)
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def axis_angle(axis, angle):
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def test_random_ports_meet_face_to_face():
    """Independent check: docked port origins coincide and normals are opposite."""
    rng = np.random.default_rng(7)
    for _ in range(50):
        pa_pos, pb_pos = rng.normal(size=3), rng.normal(size=3)
        Ra, Rb = random_rotation(rng), random_rotation(rng)
        roll = rng.uniform(-math.pi, math.pi)
        pa = Transform(Ra, pa_pos)
        pb = Transform(Rb, pb_pos)
        rel = joint_transform(Port("a", pa), Port("b", pb), roll)

        # port origins in the frame of module a
        oa = pa_pos
        ob = np.array(rel.apply(tuple(pb_pos)))
        assert np.allclose(oa, ob, atol=1e-9)

        na = Ra[:, 0]
        nb = np.array(rel.rotate(tuple(Rb[:, 0])))
        assert np.allclose(na, -nb, atol=1e-9)

        # up of b is up of a turned by roll about a's normal
        ua = Ra[:, 2]
        ub = np.array(rel.rotate(tuple(Rb[:, 2])))
        assert np.allclose(ub, axis_angle(na, roll) @ ua, atol=1e-9)


def test_branching_example():
    a = poses(example("chain.json"), root="body", origin="root")
    assert close(a.poses["nose"].t, (0.27, 0, 0))
    assert close(a.poses["tail"].t, (-0.25, 0, 0))
    assert close(a.poses["left_pod"].t, (0, 0.16, 0))
    assert close(a.poses["right_pod"].t, (0, -0.16, 0))
    assert close_mat(a.poses["left_pod"].R, np.eye(3))
    # rolled 180 about the right port normal (-y)
    assert close_mat(a.poses["right_pod"].R, np.diag([-1, 1, -1]))


def test_centre_of_mass_of_branching_example():
    a = poses(example("chain.json"), root="body")
    assert a.origin_name == "com"
    # masses: nose 1.5, body 3, pods 0.8 each, tail 1.2, com at each module origin
    total = 1.5 + 3 + 0.8 + 0.8 + 1.2
    x = (1.5 * 0.27 + 0.8 * 0 + 0.8 * 0 + 1.2 * -0.25) / total
    assert close(a.origin, (x, 0, 0))


def test_com_offset_inside_module():
    data = chain_of_cubes(2)
    data["types"]["cube"]["mass"] = 1.0
    data["types"]["cube"]["com"] = [0.05, 0, 0]
    a = poses(data)
    assert close(a.origin, (0.15, 0, 0))


def test_origin_defaults_to_root_without_masses():
    a = poses(chain_of_cubes(2))
    assert a.origin_name == "root"
    with pytest.raises(DockgraphError, match="mass"):
        poses(chain_of_cubes(2), origin="com")


def test_some_masses_missing():
    data = example("chain.json")
    del data["types"]["tail"]["mass"]
    a = poses(data)
    assert a.origin_name == "root"
    with pytest.raises(DockgraphError, match="tail"):
        poses(data, origin="com")
