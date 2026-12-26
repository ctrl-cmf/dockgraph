import copy
import json
import math
from pathlib import Path

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def close(a, b, tol=1e-9):
    return len(a) == len(b) and all(math.isclose(x, y, abs_tol=tol) for x, y in zip(a, b))


def close_mat(a, b, tol=1e-9):
    return all(close(ra, rb, tol) for ra, rb in zip(a, b))


def by_name(layout):
    return {t["name"]: t for t in layout["thrusters"]}


def example(name):
    return json.loads((EXAMPLES / name).read_text())


def write(tmp_path, data, filename="assembly.json"):
    p = tmp_path / filename
    p.write_text(json.dumps(data))
    return str(p)


def block(ports, thrusters=None, mass=None):
    """A cube-like module type with ports given as {name: (position, normal)}."""
    t = {"ports": {n: {"position": list(p), "normal": list(d)} for n, (p, d) in ports.items()}}
    if thrusters:
        t["thrusters"] = thrusters
    if mass is not None:
        t["mass"] = mass
    return t


CUBE_PORTS = {
    "px": ((0.1, 0, 0), (1, 0, 0)),
    "nx": ((-0.1, 0, 0), (-1, 0, 0)),
    "py": ((0, 0.1, 0), (0, 1, 0)),
    "ny": ((0, -0.1, 0), (0, -1, 0)),
    "pz": ((0, 0, 0.1), (0, 0, 1)),
    "nz": ((0, 0, -0.1), (0, 0, -1)),
}


def chain_of_cubes(n, rolls=None):
    """n cubes in a row along x, each docked px to the next one's nx."""
    rolls = rolls or [0] * (n - 1)
    return {
        "name": "row",
        "types": {"cube": block(CUBE_PORTS, [{"name": "up", "position": [0, 0, 0.05], "direction": [0, 0, 1]}])},
        "modules": {f"m{i}": "cube" for i in range(n)},
        "connections": [
            {"a": f"m{i}.px", "b": f"m{i + 1}.nx", "roll": rolls[i]} for i in range(n - 1)
        ],
    }


def edited(data, fn):
    data = copy.deepcopy(data)
    fn(data)
    return data
