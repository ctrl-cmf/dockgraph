import json

import pytest

from dockgraph import DockgraphError, assemble, load, parse
from dockgraph.cli import format_layout

from helpers import EXAMPLES, by_name, chain_of_cubes, close, example


def test_chain_layout_about_centre_of_mass():
    a = assemble(load(str(EXAMPLES / "chain.json")))
    layout = a.layout()
    assert layout["name"] == "chain"
    t = by_name(layout)
    assert list(t) == [
        "nose_vertical", "surge_left", "surge_right",
        "left_pod/pod_vertical", "right_pod/pod_vertical", "tail_sway",
    ]
    total = 1.5 + 3.0 + 0.8 + 0.8 + 1.2
    # x of each module origin from the body origin, root is the nose
    com = (3.0 * -0.27 + 0.8 * -0.27 + 0.8 * -0.27 + 1.2 * -0.52) / total
    assert close(t["nose_vertical"]["position"], (0.04 - com, 0, 0), 1e-6)
    assert close(t["surge_left"]["position"], (-0.27 - 0.1 - com, 0.12, 0), 1e-6)
    assert close(t["left_pod/pod_vertical"]["position"], (-0.27 - com, 0.18, 0), 1e-6)
    # right pod is rolled 180 deg about y, so its thruster ends up at y -0.16 + 0.02
    assert close(t["right_pod/pod_vertical"]["position"], (-0.27 - com, -0.14, 0), 1e-6)
    assert close(t["right_pod/pod_vertical"]["direction"], (0, 0, -1), 1e-6)
    assert close(t["tail_sway"]["position"], (-0.52 - 0.06 - com, 0, 0), 1e-6)
    assert close(t["tail_sway"]["direction"], (0, 1, 0), 1e-6)


def test_root_origin_and_other_root():
    desc = load(str(EXAMPLES / "chain.json"))
    t = by_name(assemble(desc, origin="root").layout())
    # root is the first module, the nose
    assert close(t["nose_vertical"]["position"], (0.04, 0, 0), 1e-6)
    assert close(t["surge_left"]["position"], (-0.37, 0.12, 0), 1e-6)

    t = by_name(assemble(desc, root="body", origin="root").layout())
    assert close(t["nose_vertical"]["position"], (0.31, 0, 0), 1e-6)
    assert close(t["surge_left"]["position"], (-0.1, 0.12, 0), 1e-6)


def test_directions_are_unit_vectors():
    layout = assemble(load(str(EXAMPLES / "chain.json"))).layout()
    for t in layout["thrusters"]:
        assert sum(x * x for x in t["direction"]) == pytest.approx(1)


def test_unique_thruster_names_are_kept():
    data = example("chain.json")
    layout = assemble(parse(data)).layout()
    assert "surge_left" in by_name(layout)


def test_limits_are_passed_through():
    data = chain_of_cubes(2)
    data["types"]["cube"]["thrusters"][0]["max_forward"] = 40
    data["types"]["cube"]["thrusters"][0]["max_reverse"] = 30
    layout = assemble(parse(data)).layout()
    assert layout["thrusters"][0]["max_forward"] == 40
    assert layout["thrusters"][1]["max_reverse"] == 30
    text = format_layout(layout)
    assert '"max_forward": 40' in text
    assert json.loads(text) == layout


def test_no_thrusters():
    data = chain_of_cubes(2)
    del data["types"]["cube"]["thrusters"]
    with pytest.raises(DockgraphError, match="no module has thrusters"):
        assemble(parse(data)).layout()


def test_format_one_thruster_per_line():
    layout = assemble(load(str(EXAMPLES / "ring.json"))).layout()
    text = format_layout(layout)
    assert json.loads(text) == layout
    assert text.count("\n") == len(layout["thrusters"]) + 5


def test_layout_loads_with_thrustmix():
    thrustmix_layout = pytest.importorskip("thrustmix.layout")
    import tempfile
    from pathlib import Path

    for name in ("chain.json", "ring.json"):
        layout = assemble(load(str(EXAMPLES / name))).layout()
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "layout.json"
            p.write_text(format_layout(layout))
            tm = thrustmix_layout.load(str(p))
        assert tm.name == layout["name"]
        assert tm.names == [t["name"] for t in layout["thrusters"]]
        for got, want in zip(tm.thrusters, layout["thrusters"]):
            assert close(got.position, want["position"])
            assert close(got.direction, want["direction"])


def test_thrustmix_allocation_sees_the_rolled_pod():
    pytest.importorskip("thrustmix.layout")
    from thrustmix.layout import from_dict

    tm = from_dict(assemble(load(str(EXAMPLES / "chain.json"))).layout())
    # the right pod thruster points down, so it pushes the body down at positive thrust
    i = tm.names.index("right_pod/pod_vertical")
    b = tm.matrix()
    assert b[2][i] == pytest.approx(-1)
    # left pod points up
    j = tm.names.index("left_pod/pod_vertical")
    assert b[2][j] == pytest.approx(1)
    # together they make roll torque in the same sense? left up and right down: roll about x
    # torque = p x d; left pod at +y, force +z: (p x d)_x = p_y * d_z - p_z * d_y > 0
    assert b[3][j] > 0 and b[3][i] > 0
