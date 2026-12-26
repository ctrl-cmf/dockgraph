"""Placing modules by following the docking connections."""

import math
from collections import deque
from dataclasses import dataclass

from .model import DockgraphError
from .transform import Transform, matmul, norm, rot_x, rot_z, rotation_angle, sub

# How far a loop may fail to close before it counts as inconsistent.
POSITION_TOL = 1e-6  # metres
ANGLE_TOL = 1e-6     # radians


def dock_transform(roll):
    """Pose of port b's frame in port a's frame when the two ports are docked.

    The faces touch, so the outward normals point at each other and the port
    x axes are opposite. With roll 0 the up axes line up, which is a half turn
    about z. A positive roll turns module b further about port a's outward
    normal, right-handed.
    """
    return Transform(matmul(rot_x(roll), rot_z(math.pi)))


def joint_transform(port_a, port_b, roll):
    """Pose of module b in module a's frame."""
    return port_a.pose @ dock_transform(roll) @ port_b.pose.inverse()


@dataclass
class Assembly:
    name: str
    desc: object
    root: str
    poses: dict        # module name -> pose in the root module frame
    loops: list        # connections that close a loop, all checked
    origin: tuple      # point used as the layout origin, in the root frame
    origin_name: str   # "com" or "root"

    def module_type(self, module):
        return self.desc.types[self.desc.modules[module]]

    def centre_of_mass(self):
        total = 0.0
        acc = [0.0, 0.0, 0.0]
        for m, pose in self.poses.items():
            mt = self.module_type(m)
            p = pose.apply(mt.com)
            for i in range(3):
                acc[i] += mt.mass * p[i]
            total += mt.mass
        return tuple(x / total for x in acc)

    def _thruster_names(self):
        """Thruster names stay as they are unless two modules use the same one."""
        count = {}
        for m in self.poses:
            for t in self.module_type(m).thrusters:
                count[t.name] = count.get(t.name, 0) + 1
        names = {}
        for m in self.poses:
            for t in self.module_type(m).thrusters:
                names[(m, t.name)] = t.name if count[t.name] == 1 else f"{m}/{t.name}"
        return names

    def layout(self, name=None, digits=6):
        """Merged thruster layout as a dict in thrustmix format."""
        def r(x):
            y = round(x, digits)
            return 0.0 if y == 0 else y

        names = self._thruster_names()
        thrusters = []
        for m, pose in self.poses.items():
            for t in self.module_type(m).thrusters:
                p = sub(pose.apply(t.position), self.origin)
                d = pose.rotate(t.direction)
                item = {
                    "name": names[(m, t.name)],
                    "position": [r(x) for x in p],
                    "direction": [r(x) for x in d],
                }
                if t.max_forward is not None:
                    item["max_forward"] = t.max_forward
                if t.max_reverse is not None:
                    item["max_reverse"] = t.max_reverse
                thrusters.append(item)
        if not thrusters:
            raise DockgraphError("no module has thrusters, nothing to write")
        return {"name": name or self.name, "thrusters": thrusters}

    def module_poses(self, digits=6):
        """Pose of every module relative to the layout origin."""
        out = {}
        for m, pose in self.poses.items():
            t = sub(pose.t, self.origin)
            out[m] = {
                "position": [round(x, digits) + 0.0 for x in t],
                "rotation": [[round(x, digits) + 0.0 for x in row] for row in pose.R],
            }
        return out


def _check_connections(desc):
    used = {}
    adj = {m: [] for m in desc.modules}
    for c in desc.connections:
        if c.a[0] == c.b[0]:
            raise DockgraphError(f"connection {c.label()}: a module cannot dock to itself")
        for end in (c.a, c.b):
            if end in used:
                raise DockgraphError(
                    f"port {'.'.join(end)} is used by both {used[end].label()} and {c.label()}"
                )
            used[end] = c
        adj[c.a[0]].append((c.b[0], c, False))
        adj[c.b[0]].append((c.a[0], c, True))
    return adj


def _port(desc, end):
    return desc.types[desc.modules[end[0]]].ports[end[1]]


def _pose_error(p, q):
    dp = norm(sub(p.t, q.t))
    da = rotation_angle(matmul(transpose_r(p.R), q.R))
    return dp, da


def transpose_r(R):
    return tuple(tuple(R[j][i] for j in range(3)) for i in range(3))


def assemble(desc, root=None, origin=None):
    """Place every module relative to the root and check the result.

    root defaults to the root in the file, or the first module.
    origin is "com" or "root"; by default the centre of mass is used when
    every module has a mass, otherwise the root module frame.
    """
    if root is None:
        root = desc.root or next(iter(desc.modules))
    if root not in desc.modules:
        raise DockgraphError(f"root: no module named '{root}'")

    adj = _check_connections(desc)

    poses = {root: Transform()}
    loops = []
    checked = set()
    tree = set()  # ids of connections used to place a module
    queue = deque([root])
    while queue:
        m = queue.popleft()
        for other, c, flipped in adj[m]:
            if not flipped:
                rel = joint_transform(_port(desc, c.a), _port(desc, c.b), c.roll)
            else:
                rel = joint_transform(_port(desc, c.a), _port(desc, c.b), c.roll).inverse()
            guess = poses[m] @ rel
            if other not in poses:
                poses[other] = guess
                tree.add(id(c))
                queue.append(other)
            elif id(c) not in tree and id(c) not in checked:
                checked.add(id(c))
                dp, da = _pose_error(poses[other], guess)
                if dp > POSITION_TOL or da > ANGLE_TOL:
                    raise DockgraphError(
                        f"loop does not close at {c.label()}: module '{other}' would be "
                        f"{dp:.3g} m and {math.degrees(da):.3g} deg away from where the "
                        "other connections put it"
                    )
                loops.append(c)

    missing = [m for m in desc.modules if m not in poses]
    if missing:
        raise DockgraphError(
            f"not connected to '{root}': {', '.join(missing)}"
        )

    # keep the file order of modules in the output
    poses = {m: poses[m] for m in desc.modules}

    have_mass = [desc.types[t].mass is not None for t in desc.modules.values()]
    if origin is None:
        origin = "com" if all(have_mass) else "root"
    if origin not in ("com", "root"):
        raise DockgraphError(f"unknown origin '{origin}'")
    if origin == "com" and not all(have_mass):
        without = [m for m, t in desc.modules.items() if desc.types[t].mass is None]
        raise DockgraphError(f"centre of mass needs a mass on every module, missing on: {', '.join(without)}")

    asm = Assembly(desc.name, desc, root, poses, loops, (0.0, 0.0, 0.0), origin)
    if origin == "com":
        asm.origin = asm.centre_of_mass()
    return asm
