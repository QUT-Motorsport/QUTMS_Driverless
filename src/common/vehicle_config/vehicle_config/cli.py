"""show a car's parameters

ros2 run vehicle_config show qev6 steering
ros2 run vehicle_config show --overrides
ros2 run vehicle_config show --nodes
"""

import argparse
import sys

from . import VehicleError, available, load


def short(v):
    s = str(v)
    return s if len(s) <= 60 else s[:57] + "..."


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("vehicle", nargs="?", help=f"one of {available()}")
    p.add_argument("prefix", nargs="?", default="", help="only keys starting with this")
    p.add_argument("--overrides", action="store_true", help="values a later layer replaced")
    p.add_argument("--nodes", action="store_true", help="parameters each node gets")
    args = p.parse_args()
    if args.vehicle and args.vehicle.lower() not in available() and not args.prefix:
        args.vehicle, args.prefix = None, args.vehicle

    try:
        car = load(args.vehicle)
    except VehicleError as e:
        sys.exit(str(e))

    print(f"vehicle {car.name}, layers: {', '.join(label for label, _ in car.layers)}")
    if args.overrides:
        rows = [r for r in car.overrides() if r[0].startswith(args.prefix)]
        if not rows:
            print("no overrides")
        for key, lower, old, label, new in rows:
            print(f"{key}: {short(old)} ({lower}) -> {short(new)} ({label})")
        return
    if args.nodes:
        from . import node_params_map

        for node in node_params_map():
            params, missing = car.node_params(node)
            print(f"\n{node}")
            for k, v in params.items():
                print(f"  {k}: {short(v)}")
            for k in missing:
                print(f"  missing {k}")
        return
    for key in sorted(car.sources):
        if key.startswith(args.prefix):
            print(f"{key}: {short(car.get(key))}  [{car.sources[key]}]")


if __name__ == "__main__":
    main()
