"""Offline/headless safety check. No GUI, serial connection, or motor writes."""
import argparse
import json

from .model import Arm
from .safety import SafetyModel


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", nargs=4, type=int, required=True)
    parser.add_argument("--end-raw", nargs=4, type=int)
    args = parser.parse_args()
    arm = Arm.load()
    safety = SafetyModel.load(arm)
    try:
        safety.check_raw(args.raw)
        result = {"safe_in_model": True, "raw": args.raw}
        if args.end_raw:
            result["certified_intervals"] = safety.validate_path(arm.raw_to_angles(args.raw),
                                                                 arm.raw_to_angles(args.end_raw))
        print(json.dumps(result, indent=2))
    except ValueError as exc:
        parser.exit(2, "Safety check failed: " + str(exc) + "\n")


if __name__ == "__main__":
    main()
