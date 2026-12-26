import pytest

from dockgraph import DockgraphError, assemble, parse

from helpers import CUBE_PORTS, block, chain_of_cubes, close, edited, example


def run(data, **kw):
    return assemble(parse(data), **kw)


def test_ring_closes():
    a = run(example("ring.json"))
    assert len(a.loops) == 1
    assert a.loops[0].label() == "c4.east - c3.west"
    assert close(a.poses["c3"].t, (0.2, 0.2, 0))


def test_ring_with_wrong_roll_does_not_close():
    data = example("ring.json")
    data["connections"][3]["roll"] = 90
    with pytest.raises(DockgraphError, match="loop does not close at c4.east - c3.west.*90 deg"):
        run(data)


def test_ring_with_wrong_size_does_not_close():
    data = example("ring.json")
    data["types"]["long"] = block({
        "east": ((0.15, 0, 0), (1, 0, 0)),
        "west": ((-0.15, 0, 0), (-1, 0, 0)),
        "north": ((0, 0.1, 0), (0, 1, 0)),
        "south": ((0, -0.1, 0), (0, -1, 0)),
    })
    data["modules"]["c4"] = "long"
    with pytest.raises(DockgraphError, match="loop does not close.*0.05 m"):
        run(data)


def test_loop_checked_from_either_side():
    # reverse the closing connection, the loop still has to be checked
    data = example("ring.json")
    c = data["connections"][3]
    data["connections"][3] = {"a": c["b"], "b": c["a"], "roll": 45}
    with pytest.raises(DockgraphError, match="loop does not close"):
        run(data)
    data["connections"][3]["roll"] = 0
    assert len(run(data).loops) == 1


def test_tree_has_no_loops():
    assert run(example("chain.json")).loops == []


def test_port_used_twice():
    data = chain_of_cubes(3)
    data["connections"].append({"a": "m0.px", "b": "m2.ny"})
    with pytest.raises(DockgraphError, match="port m0.px is used by both"):
        run(data)


def test_same_connection_twice():
    data = chain_of_cubes(2)
    data["connections"].append({"a": "m1.nx", "b": "m0.px"})
    with pytest.raises(DockgraphError, match="used by both"):
        run(data)


def test_module_docked_to_itself():
    data = chain_of_cubes(1)
    data["connections"].append({"a": "m0.px", "b": "m0.nx"})
    with pytest.raises(DockgraphError, match="cannot dock to itself"):
        run(data)


def test_disconnected_modules():
    data = chain_of_cubes(3)
    data["connections"].pop()
    with pytest.raises(DockgraphError, match="not connected to 'm0': m2"):
        run(data)


def test_single_module():
    a = run(chain_of_cubes(1))
    assert list(a.poses) == ["m0"]


@pytest.mark.parametrize("change, message", [
    (lambda d: d["connections"].append({"a": "m0.py", "b": "m5.nx"}), "no module named 'm5'"),
    (lambda d: d["connections"].append({"a": "m0.py", "b": "m1.top"}), "no port 'top'"),
    (lambda d: d["connections"].append({"a": "m0py", "b": "m1.nx"}), "expected 'module.port'"),
    (lambda d: d["modules"].update({"m9": "sphere"}), "unknown type"),
    (lambda d: d["types"]["cube"]["ports"].update({"bad": {"position": [0, 0, 0]}}), "needs a normal"),
    (lambda d: d["types"]["cube"]["ports"].update({"bad": {"normal": [0, 0, 0]}}), "normal must not be zero"),
    (lambda d: d["types"]["cube"]["ports"].update({"bad": {"normal": [1, 0, 0], "up": [2, 0, 0]}}), "parallel"),
    (lambda d: d["types"]["cube"]["ports"].update({"bad": {"normal": [1, 0], }}), "three numbers"),
    (lambda d: d["types"]["cube"]["ports"].update({"bad": {"normal": [1, 0, 0], "rpy": [0, 0, 0]}}), "not both"),
    (lambda d: d["types"]["cube"].update({"mass": -1}), "mass must be greater"),
    (lambda d: d["types"]["cube"]["thrusters"][0].update({"direction": [0, 0, 0]}), "direction must not be zero"),
    (lambda d: d.update({"root": "nobody"}), "root: no module"),
    (lambda d: d["connections"][0].update({"roll": "ninety"}), "roll must be a number"),
])
def test_bad_input(change, message):
    with pytest.raises(DockgraphError, match=message):
        run(edited(chain_of_cubes(2), change))


def test_unknown_root_argument():
    with pytest.raises(DockgraphError, match="root"):
        run(chain_of_cubes(2), root="m7")


def test_modules_as_list():
    data = chain_of_cubes(2)
    data["modules"] = [{"name": "m0", "type": "cube"}, {"name": "m1", "type": "cube"}]
    a = run(data, origin="root")
    assert close(a.poses["m1"].t, (0.2, 0, 0))
    data["modules"].append({"name": "m0", "type": "cube"})
    with pytest.raises(DockgraphError, match="duplicate module name"):
        run(data)
