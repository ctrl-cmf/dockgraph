"""Reading the assembly description.

The input is a JSON object with module types, the modules that are placed,
and the docking connections between them:

    {
      "name": "chain",
      "types": {
        "body": {
          "mass": 2.0,
          "com": [0, 0, 0],
          "ports": {
            "front": {"position": [0.15, 0, 0], "normal": [1, 0, 0], "up": [0, 0, 1]},
            "back":  {"position": [-0.15, 0, 0], "normal": [-1, 0, 0]}
          },
          "thrusters": [
            {"name": "t1", "position": [0, 0.1, 0], "direction": [1, 0, 0]}
          ]
        }
      },
      "modules": {"a": "body", "b": "body"},
      "connections": [{"a": "a.front", "b": "b.back", "roll": 0}]
    }

All vectors are in the module's own frame, x forward, y left, z up, in metres.
"""

import json
import math
from dataclasses import dataclass, field

from .transform import Transform, frame_from_normal_up, from_rpy, normalize


class DockgraphError(ValueError):
    """Raised when an assembly description cannot be read or assembled."""


@dataclass(frozen=True)
class Port:
    name: str
    pose: Transform  # port frame in the module frame, x axis = outward normal


@dataclass(frozen=True)
class Thruster:
    name: str
    position: tuple
    direction: tuple
    max_forward: float = None
    max_reverse: float = None


@dataclass(frozen=True)
class ModuleType:
    name: str
    ports: dict
    thrusters: tuple = ()
    mass: float = None
    com: tuple = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Connection:
    a: tuple  # (module, port)
    b: tuple
    roll: float = 0.0  # radians

    def label(self):
        return f"{'.'.join(self.a)} - {'.'.join(self.b)}"


@dataclass
class Description:
    name: str
    types: dict = field(default_factory=dict)
    modules: dict = field(default_factory=dict)  # module name -> type name, in file order
    connections: list = field(default_factory=list)
    root: str = None


def _number(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DockgraphError(f"{what} must be a number")
    if not math.isfinite(value):
        raise DockgraphError(f"{what} must be finite")
    return float(value)


def _vec3(value, what):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise DockgraphError(f"{what} must be a list of three numbers")
    return tuple(_number(x, what) for x in value)


def _name(value, what):
    if not isinstance(value, str) or not value:
        raise DockgraphError(f"{what} must be a non-empty string")
    return value


def _object(value, what):
    if not isinstance(value, dict):
        raise DockgraphError(f"{what} must be an object")
    return value


def _port(pname, data, where):
    data = _object(data, where)
    pos = _vec3(data.get("position", [0, 0, 0]), f"{where}: position")
    if "rpy" in data:
        if "normal" in data or "up" in data:
            raise DockgraphError(f"{where}: give either rpy or normal/up, not both")
        r, p, y = _vec3(data["rpy"], f"{where}: rpy")
        R = from_rpy(r, p, y)
    else:
        if "normal" not in data:
            raise DockgraphError(f"{where}: port needs a normal or an rpy orientation")
        normal = _vec3(data["normal"], f"{where}: normal")
        if "up" in data:
            up = _vec3(data["up"], f"{where}: up")
        else:
            # module z, unless the port faces up or down, then module x
            n = normalize(normal) if any(normal) else (0.0, 0.0, 0.0)
            up = (1.0, 0.0, 0.0) if abs(n[2]) > 1 - 1e-9 else (0.0, 0.0, 1.0)
        try:
            normalize(normal)
        except ValueError:
            raise DockgraphError(f"{where}: normal must not be zero")
        try:
            R = frame_from_normal_up(normal, up)
        except ValueError:
            raise DockgraphError(f"{where}: up must not be zero or parallel to the normal")
    return Port(pname, Transform(R, pos))


def _limit(value, what):
    x = _number(value, what)
    if x <= 0:
        raise DockgraphError(f"{what} must be greater than zero")
    return x


def _thruster(i, data, where):
    where = f"{where}: thruster {i}"
    data = _object(data, where)
    name = _name(data.get("name", f"t{i + 1}"), f"{where} name")
    pos = _vec3(data.get("position"), f"{where} '{name}': position")
    d = _vec3(data.get("direction"), f"{where} '{name}': direction")
    try:
        d = normalize(d)
    except ValueError:
        raise DockgraphError(f"{where} '{name}': direction must not be zero")
    fwd = _limit(data["max_forward"], f"{where} '{name}': max_forward") if "max_forward" in data else None
    rev = _limit(data["max_reverse"], f"{where} '{name}': max_reverse") if "max_reverse" in data else None
    return Thruster(name, pos, d, fwd, rev)


def _module_type(tname, data):
    where = f"type '{tname}'"
    data = _object(data, where)
    ports_raw = _object(data.get("ports", {}), f"{where}: ports")
    ports = {}
    for pname, pdata in ports_raw.items():
        if "." in pname:
            raise DockgraphError(f"{where}: port name '{pname}' must not contain '.'")
        ports[pname] = _port(pname, pdata, f"{where}: port '{pname}'")

    thr_raw = data.get("thrusters", [])
    if not isinstance(thr_raw, list):
        raise DockgraphError(f"{where}: thrusters must be a list")
    thrusters = tuple(_thruster(i, t, where) for i, t in enumerate(thr_raw))
    names = [t.name for t in thrusters]
    for n in names:
        if names.count(n) > 1:
            raise DockgraphError(f"{where}: duplicate thruster name '{n}'")

    mass = None
    if "mass" in data:
        mass = _number(data["mass"], f"{where}: mass")
        if mass <= 0:
            raise DockgraphError(f"{where}: mass must be greater than zero")
    com = _vec3(data.get("com", [0, 0, 0]), f"{where}: com")
    if "com" in data and mass is None:
        raise DockgraphError(f"{where}: com is given but mass is not")
    return ModuleType(tname, ports, thrusters, mass, com)


def _endpoint(text, desc, where):
    if not isinstance(text, str) or text.count(".") != 1:
        raise DockgraphError(f"{where}: expected 'module.port', got {json.dumps(text)}")
    m, p = text.split(".")
    if m not in desc.modules:
        raise DockgraphError(f"{where}: no module named '{m}'")
    ports = desc.types[desc.modules[m]].ports
    if p not in ports:
        raise DockgraphError(f"{where}: module '{m}' has no port '{p}'")
    return (m, p)


def parse(data):
    """Build a Description from a parsed JSON object."""
    data = _object(data, "assembly")
    desc = Description(str(data.get("name", "assembly")))

    types = _object(data.get("types"), "types")
    if not types:
        raise DockgraphError("types must not be empty")
    for tname, tdata in types.items():
        desc.types[_name(tname, "type name")] = _module_type(tname, tdata)

    modules = data.get("modules")
    if isinstance(modules, list):
        items = []
        for item in modules:
            item = _object(item, "module")
            items.append((_name(item.get("name"), "module name"), item.get("type")))
    elif isinstance(modules, dict):
        items = list(modules.items())
    else:
        raise DockgraphError("modules must be an object or a list")
    if not items:
        raise DockgraphError("modules must not be empty")
    for mname, tname in items:
        if "." in mname:
            raise DockgraphError(f"module name '{mname}' must not contain '.'")
        if mname in desc.modules:
            raise DockgraphError(f"duplicate module name '{mname}'")
        if tname not in desc.types:
            raise DockgraphError(f"module '{mname}': unknown type {json.dumps(tname)}")
        desc.modules[mname] = tname

    conns = data.get("connections", [])
    if not isinstance(conns, list):
        raise DockgraphError("connections must be a list")
    for i, c in enumerate(conns):
        where = f"connection {i + 1}"
        c = _object(c, where)
        if "a" not in c or "b" not in c:
            raise DockgraphError(f"{where}: needs 'a' and 'b' endpoints")
        a = _endpoint(c["a"], desc, where)
        b = _endpoint(c["b"], desc, where)
        roll = math.radians(_number(c.get("roll", 0), f"{where}: roll"))
        desc.connections.append(Connection(a, b, roll))

    if "root" in data:
        root = data["root"]
        if root not in desc.modules:
            raise DockgraphError(f"root: no module named {json.dumps(root)}")
        desc.root = root
    return desc


def load(path):
    """Read an assembly description from a JSON file."""
    try:
        with open(path) as f:
            data = json.load(f)
    except OSError as e:
        raise DockgraphError(f"{path}: {e.strerror}")
    except json.JSONDecodeError as e:
        raise DockgraphError(f"{path}: invalid JSON ({e})")
    try:
        return parse(data)
    except DockgraphError as e:
        raise DockgraphError(f"{path}: {e}")
