#!/usr/bin/env python3
"""XLeRobot servo bring-up CLI. See tools/xlbus.py and calibration/README.md.

  python3 tools/xl.py ports
  python3 tools/xl.py scan    --port P
  python3 tools/xl.py info    --port P --id 6
  python3 tools/xl.py id      --port P --id 1 --new 6
  python3 tools/xl.py homing  --port P --id 1 --value -1100
  python3 tools/xl.py goto    --port P --id 1 --target 1200
  python3 tools/xl.py release --port P --ids 1-6
"""
import argparse, sys
from xlbus import Bus, ports


def ids(spec):
    out = []
    for part in spec.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    for name in ("scan", "info", "release"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        if name == "info":
            p.add_argument("--id", type=int, required=True)
        if name == "release":
            p.add_argument("--ids", default="1-15")
    for name in ("id", "homing", "goto"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        p.add_argument("--id", type=int, required=True)
        if name == "id":
            p.add_argument("--new", type=int, required=True)
        if name == "homing":
            p.add_argument("--value", type=int, required=True)
        if name == "goto":
            p.add_argument("--target", type=int, required=True)
            p.add_argument("--step", type=int, default=4)
            p.add_argument("--dwell", type=float, default=0.03)
    a = ap.parse_args()

    if a.cmd == "ports":
        print("\n".join(ports()) or "no serial device found")
        return

    with Bus(a.port) as bus:
        if a.cmd == "scan":
            found = bus.scan()
            print("ids on %s: %s" % (a.port, found))
            for i in found:
                print("  id %d  pos %d  offset %d  torque %d  mode %d"
                      % (i, bus.read(i, "pos", 2), bus.read(i, "homing", 2),
                         bus.read_byte(i, "torque"), bus.read_byte(i, "mode")))
        elif a.cmd == "info":
            byte_regs = {"id", "baud", "phase", "mode", "torque", "lock"}
            for name in ("id", "pos", "goal", "homing", "min", "max", "torque",
                         "mode", "load", "phase", "lock", "torque_limit"):
                try:
                    v = bus.read_byte(a.id, name) if name in byte_regs else bus.read(a.id, name, 2)
                    print("%-13s %d" % (name, v))
                except IOError:
                    print("%-13s ?" % name)
        elif a.cmd == "id":
            bus.set_id(a.id, a.new)
            print("id %d -> %d ok" % (a.id, a.new))
        elif a.cmd == "homing":
            bus.set_homing(a.id, a.value)
            print("offset %d ok, pos now %d" % (a.value, bus.read(a.id, "pos", 2)))
        elif a.cmd == "goto":
            bus.ramp(a.id, a.target, a.step, a.dwell,
                     lambda g, p, l: print("goal %d pos %d load %d" % (g, p, l)))
            print("final pos", bus.read(a.id, "pos", 2))
            bus.write(a.id, "torque", 0)
            print("torque off")
        elif a.cmd == "release":
            bus.release_all(ids(a.ids))
            print("released")


if __name__ == "__main__":
    sys.exit(main())
