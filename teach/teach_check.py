#!/usr/bin/env python3
"""Check a taught program before replaying it (no arm or sim needed).

  python3 /z1_ext/teach/teach_check.py pick_demo            # teach/programs/pick_demo.json
  python3 /z1_ext/teach/teach_check.py path/to/file.json --min-z 0.05

Exit code 0 = OK, 1 = problems found, 2 = file could not be read.
"""
import argparse
import sys

import z1teach as zt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program", help="program name (in teach/programs/) or path to a .json file")
    ap.add_argument("--min-z", type=float, default=0.02,
                    help="lowest allowed tool height above the arm base plane, m (default 0.02)")
    args = ap.parse_args()

    path = zt.program_path(args.program)
    try:
        prog = zt.load_program(path)
    except (OSError, ValueError) as e:
        print("cannot read %s: %s" % (path, e))
        return 2

    print("%s  (%d waypoints, source=%s)" % (path, len(prog.get("waypoints") or []), prog.get("source")))
    model = None
    for i, wp in enumerate(prog.get("waypoints") or []):
        try:
            line = zt.format_waypoint(i, wp)
            if model is None:
                model = zt.gripper_model()
            p = zt.posture_of(model, wp["q"])
            line += "  tool xyz=(%.3f %.3f %.3f)" % (p[3], p[4], p[5])
        except Exception as e:  # malformed waypoint; the checker below reports it
            line = "%3d <malformed: %s>" % (i, e)
        print(line)

    errors, warnings = zt.check_program(prog, min_z=args.min_z)
    for w in warnings:
        print("WARNING:", w)
    for e in errors:
        print("ERROR:", e)
    print("OK" if not errors else "FAILED (%d problem%s)" % (len(errors), "" if len(errors) == 1 else "s"))
    return 0 if not errors else 1


if __name__ == "__main__":
    sys.exit(main())
