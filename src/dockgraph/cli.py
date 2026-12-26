"""Command line interface."""

import argparse
import json
import sys

from . import __version__
from .assemble import assemble
from .model import DockgraphError, load


def build_parser():
    p = argparse.ArgumentParser(
        prog="dockgraph",
        description="Assemble docked modules into one body and write the merged thrustmix layout.",
    )
    p.add_argument("assembly", help="JSON file with module types, modules and connections")
    p.add_argument("-o", "--output", help="write JSON here instead of stdout")
    p.add_argument("--root", help="module whose frame is the reference (default: root in the file, or the first module)")
    p.add_argument("--origin", choices=("com", "root"),
                   help="put the layout origin at the centre of mass or the root frame "
                        "(default: centre of mass if every module has a mass, else root)")
    p.add_argument("--name", help="layout name (default: the assembly name)")
    p.add_argument("--poses", action="store_true",
                   help="print the pose of each module instead of the thruster layout")
    p.add_argument("--digits", type=int, default=6, help="decimal places in the output (default 6)")
    p.add_argument("--version", action="version", version=f"dockgraph {__version__}")
    return p


def format_layout(layout):
    """JSON with each thruster on its own line, vectors written inline."""
    def vec(v):
        return "[" + ", ".join(json.dumps(x) for x in v) + "]"

    lines = ["{", f'  "name": {json.dumps(layout["name"])},', '  "thrusters": [']
    items = []
    for t in layout["thrusters"]:
        s = (f'    {{"name": {json.dumps(t["name"])}, "position": {vec(t["position"])}, '
             f'"direction": {vec(t["direction"])}')
        for key in ("max_forward", "max_reverse"):
            if key in t:
                s += f', "{key}": {json.dumps(t[key])}'
        items.append(s + "}")
    lines.append(",\n".join(items))
    lines += ["  ]", "}"]
    return "\n".join(lines) + "\n"


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.digits < 0:
        print("dockgraph: --digits must be zero or more", file=sys.stderr)
        return 2
    try:
        desc = load(args.assembly)
        asm = assemble(desc, root=args.root, origin=args.origin)
        if args.poses:
            text = json.dumps(asm.module_poses(args.digits), indent=2) + "\n"
        else:
            text = format_layout(asm.layout(name=args.name, digits=args.digits))
    except DockgraphError as e:
        print(f"dockgraph: {e}", file=sys.stderr)
        return 1

    if args.output:
        try:
            with open(args.output, "w") as f:
                f.write(text)
        except OSError as e:
            print(f"dockgraph: {args.output}: {e.strerror}", file=sys.stderr)
            return 1
    else:
        sys.stdout.write(text)
    return 0
