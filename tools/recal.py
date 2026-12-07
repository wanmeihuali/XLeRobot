#!/usr/bin/env python3
"""Measure one joint's travel and shift its homing offset so the low end sits at
a small margin instead of 0, keeping the whole range inside the register.

    python3 tools/recal.py --port P --ids 1 2 3 [--apply]

Sweeps monotonically: the position loop is linear, so a mod-4096 target makes
the servo drive the long way round.  Stops once the load stays above STALL for
two consecutive samples.
"""
import argparse, json, time
from xlbus import Bus

STALL = 600          # load magnitude that counts as pushing against a stop
ERR = 30             # ...or a persistent gap between goal and position, which
                     # catches light joints (the gripper) that stall far below
                     # the load threshold
MARGIN = 60          # where the low end should end up after re-offsetting
STEP, DWELL = 10, 0.03


def signed(raw):
    return -(raw & 0x7FF) if raw & 0x800 else raw


def sweep(bus, sid, target, step=STEP, dwell=DWELL):
    """Drive toward target monotonically; return (pos, load, hit_stop)."""
    cur = bus.read(sid, "pos", 2)
    bus.write(sid, "goal", cur, 2)
    bus.write(sid, "torque", 1)
    hot = 0
    goal = cur
    while goal != target:
        delta = target - goal
        goal += max(-step, min(step, delta))
        bus.write(sid, "goal", goal, 2)
        time.sleep(dwell)
        load = bus.read(sid, "load", 2) & 0x3FF
        pos = bus.read(sid, "pos", 2)
        stuck = load >= STALL or abs(goal - pos) >= ERR
        hot = hot + 1 if stuck else 0
        if hot >= 2:
            return bus.read(sid, "pos", 2), load, True
    time.sleep(0.3)
    return bus.read(sid, "pos", 2), bus.read(sid, "load", 2) & 0x3FF, False


def measure(bus, sid):
    p0 = bus.read(sid, "pos", 2)
    low, ll, low_stop = sweep(bus, sid, 0)
    high, hl, high_stop = sweep(bus, sid, 4095)
    return dict(start=p0, low=low, low_load=ll, low_stop=low_stop,
                high=high, high_load=hl, high_stop=high_stop)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--ids", type=int, nargs="+", required=True)
    ap.add_argument("--apply", action="store_true", help="写回新零偏并复验")
    a = ap.parse_args()

    out = {}
    with Bus(a.port) as bus:
        n = len(bus.scan())
        for i in range(1, n + 1):
            bus.write(i, "goal", bus.read(i, "pos", 2), 2)
            bus.write(i, "torque", 1)
        time.sleep(0.3)
        for sid in a.ids:
            old = signed(bus.read(sid, "homing", 2))
            m = measure(bus, sid)
            if not (m["low_stop"] and m["high_stop"]):
                print("id %d  old %6d  low %4d(%s) high %4d(%s)  跨度不完整，不改零偏"
                      % (sid, old, m["low"], "stop" if m["low_stop"] else "edge",
                         m["high"], "stop" if m["high_stop"] else "edge"), flush=True)
                out[sid] = dict(old=old, **m, span=None)
                continue
            span = (m["high"] - m["low"]) % 4096
            new = old + (m["low"] - MARGIN)
            print("id %d  old %6d  low %4d  high %4d  span %4d (%5.1f deg)  -> offset %6d"
                  % (sid, old, m["low"], m["high"], span, span * 360 / 4096, new), flush=True)
            out[sid] = dict(old=old, **m, span=span, offset=new)
            if a.apply:
                bus.set_homing(sid, new)
                time.sleep(0.2)
                print("        written, low end now reads %d" % bus.read(sid, "pos", 2), flush=True)
        json.dump(out, open("calibration/last_recal.json", "w"), indent=2)


if __name__ == "__main__":
    main()
