"""Command-line preview; never opens a serial port."""
import argparse
import json

from .model import Arm, IKError


def main():
    parser = argparse.ArgumentParser(description="Offline lamp FK/IK preview (mm and degrees; no motor output)")
    parser.add_argument("--config")
    parser.add_argument("--seed", type=float, nargs=4, default=None,
                        metavar=("YAW", "SHOULDER", "ELBOW", "HEAD"))
    sub = parser.add_subparsers(dest="mode", required=True)
    fk = sub.add_parser("fk", help="Joint angles -> camera/reference pose")
    fk.add_argument("angles", type=float, nargs=4)
    ik = sub.add_parser("ik", help="Desired camera/reference XYZ and absolute head pitch")
    ik.add_argument("position", type=float, nargs=3)
    ik.add_argument("--pitch", type=float, required=True)
    table = sub.add_parser("table", help="Tabletop XY target, downward beam elevation, and source height")
    table.add_argument("xy", type=float, nargs=2)
    table.add_argument("--elevation", type=float, required=True)
    table.add_argument("--source-height", type=float, required=True)
    args = parser.parse_args()
    try:
        arm = Arm.load(args.config)
        if args.mode == "fk":
            raw = arm.angles_to_raw(args.angles)
            result = {"pose": arm.forward(args.angles), "raw_preview": raw}
        elif args.mode == "ik":
            result = {"solutions": arm.inverse(args.position, args.pitch, args.seed)}
        else:
            result = arm.table_inverse(args.xy, args.elevation, args.source_height, args.seed)
        result["hardware_verified"] = arm.hardware_verified
        result["notice"] = "SIMULATION ONLY: provisional optical mounting; no collision or trajectory validation"
        print(json.dumps(result, indent=2))
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(2, f"IK/configuration error: {exc}\n")


if __name__ == "__main__":
    main()
