# dockgraph

Takes modules of a modular underwater robot that are docked together and
treats them as one rigid body. It works out where every module ends up and
writes the thrusters of all of them as one
[thrustmix](https://github.com/ctrl-cmf/thrustmix) layout, so the allocation
can be solved for the whole assembly.

## Install

```
pip install .
```

Needs Python 3.10+. It only uses the standard library.

## Quick example

The input is a JSON file with module types, the modules that are placed, and
which ports are docked. `examples/chain.json` has a body with a nose, a tail
and a pod on each side:

```
$ dockgraph examples/chain.json
{
  "name": "chain",
  "thrusters": [
    {"name": "nose_vertical", "position": [0.295616, 0.0, 0.0], "direction": [0.0, 0.0, 1.0]},
    {"name": "surge_left", "position": [-0.114384, 0.12, 0.0], "direction": [1.0, 0.0, 0.0]},
    {"name": "surge_right", "position": [-0.114384, -0.12, 0.0], "direction": [1.0, 0.0, 0.0]},
    {"name": "left_pod/pod_vertical", "position": [-0.014384, 0.18, 0.0], "direction": [0.0, 0.0, 1.0]},
    {"name": "right_pod/pod_vertical", "position": [-0.014384, -0.14, 0.0], "direction": [0.0, 0.0, -1.0]},
    {"name": "tail_sway", "position": [-0.324384, 0.0, 0.0], "direction": [0.0, 1.0, 0.0]}
  ]
}
```

The right pod is docked with `"roll": 180`, so it is upside down and its
vertical thruster points down. Both pods use a thruster called
`pod_vertical`, so the module name is put in front to keep the names
different.

Positions are relative to the centre of mass of the assembly, because every
module type in this file has a mass. Then:

```
dockgraph examples/chain.json -o merged.json
thrustmix solve merged.json -w surge=1
```

Other options:

```
dockgraph assembly.json --root body        # module whose frame is the reference
dockgraph assembly.json --origin root      # don't move the origin to the centre of mass
dockgraph assembly.json --poses            # pose of each module instead of the layout
```

From Python:

```python
from dockgraph import load, assemble

body = assemble(load("examples/chain.json"))
layout = body.layout()
print(body.poses["tail"].t)
```

## Input format

```json
{
  "name": "chain",
  "types": {
    "body": {
      "mass": 3.0,
      "ports": {
        "front": {"position": [0.15, 0, 0], "normal": [1, 0, 0]},
        "back": {"position": [-0.15, 0, 0], "normal": [-1, 0, 0]}
      },
      "thrusters": [
        {"name": "surge_left", "position": [-0.1, 0.12, 0], "direction": [1, 0, 0]}
      ]
    }
  },
  "modules": {"body": "body", "nose": "nose"},
  "connections": [{"a": "body.front", "b": "nose.back", "roll": 0}]
}
```

- Everything is in the module's own frame, x forward, y left, z up, in metres.
- A port has a position and an outward `normal`. `up` is the roll reference
  of the port; if it is left out it is the module's z axis, or the x axis for
  a port that faces straight up or down. Instead of `normal` and `up` a port
  can give `"rpy": [roll, pitch, yaw]` in radians, where the port frame's x
  axis is the outward normal and its z axis is up.
- `roll` on a connection is in degrees. It turns the second module about the
  outward normal of the first port, right-handed. 0 means the up axes of the
  two ports line up.
- `mass` and `com` are optional. `com` is the centre of mass of the module
  in its own frame.
- `modules` can also be a list of `{"name": ..., "type": ...}`.
- Thrusters can have `max_forward` and `max_reverse`, which are copied to
  the layout.

## How modules are placed

One module is the root (the `root` in the file, `--root`, or the first
module). Its frame is the starting frame. The other modules are reached by
going through the connections, and each docking fixes the pose of the next
module: the two port positions meet, the outward normals point at each other,
and the up axes are lined up and then turned by the roll.

Checks:

- A port can only be used in one connection.
- A module cannot dock to itself.
- Every module has to be connected to the root.
- If the connections form a loop, the pose found around the loop has to match
  the pose already found, within 1e-6 m and 1e-6 rad. `examples/ring.json`
  is four corner modules in a square, and the last connection closes the loop.

## Limitations

- Docking is rigid. There is no play or angle in a joint, and modules can't
  move relative to each other after docking.
- Only the mass and centre of mass are combined. Inertia tensors are not
  computed.
- The centre of mass uses the module origins if `com` is not given.
- Port names and module names cannot contain a dot.

## Tests

```
pip install -e ".[test]"
pip install numpy git+https://github.com/ctrl-cmf/thrustmix   # optional, for the geometry and load checks
pytest
```

## License

MIT
