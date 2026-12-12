#!/usr/bin/env python3
"""Supervised ID-5 motion verification; NOT automatic hard-stop discovery.

Run from the repository root with .venv/bin/python tools/verify_wrist.py.
Keep the forearm supported, clear the wrist's full swept volume, and keep the
12 V disconnect accessible. Host feedback is not a safety-rated force limit.
Only ID 5 is commanded. No EEPROM writes or calibration changes are made.
Current thresholds are raw register units, not calibrated contact forces.
"""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import time

from xlbus import Bus

SID = 5
LOW, HIGH = 346, 3749  # measured 146..3949, with 200 counts clearance each end
STEP, PERIOD = 4, 0.04
LOAD_LIMIT, CURRENT_RAW_LIMIT = 200, 100
OUTPUT_CAP = 250  # temporary SRAM torque/output limit; NOT a calibrated torque


class CheckedBus(Bus):
    def _xfer(self, sid, instr, params, n, tries=1):
        # One short attempt during motion. A bad/absent frame aborts the test.
        frame = super()._xfer(sid, instr, params, n, tries=tries)
        if (sum(frame[2:]) & 255) != 255:
            raise IOError('reply checksum mismatch')
        if frame[4] != 0:
            raise IOError(f'servo status error: 0x{frame[4]:02x}')
        return frame


def plan():
    mid = (LOW + HIGH) // 2
    half = min(mid - LOW, HIGH - mid)
    return [mid, mid + 100, mid - 100, mid,
            mid + half // 2, mid - half // 2, mid,
            LOW, HIGH, mid]


def diagnose(port):
    """Read-only temperature cross-check. Never writes any servo register."""
    temperatures = []
    with CheckedBus(port, timeout=0.05) as bus:
        if bus.read_byte(SID, 'torque') != 0:
            raise RuntimeError('ID 5 torque is ON; stop the active controller first')
        print('READ ONLY: 30 paired samples; no torque/configuration writes.', flush=True)
        for index in range(30):
            if bus.read_byte(SID, 'torque') != 0:
                raise RuntimeError('torque changed during diagnosis; stop other controllers')
            # Compare the original 15-byte feedback block with a dedicated
            # voltage/temperature read. These are sequential, not simultaneous.
            data = bus._xfer(SID, 2, [56, 15], 15)[5:-1]
            short = bus._xfer(SID, 2, [62, 2], 2)[5:-1]
            temperatures.extend([data[7], short[1]])
            print(f'{index+1:02d}: block_temp={data[7]} C, '
                  f'short_temp={short[1]} C, voltage={short[0]/10:.1f} V, '
                  f'raw_voltage_temp={short.hex()}', flush=True)
            time.sleep(0.2)
    print(f'Temperature readback range: {min(temperatures)}..{max(temperatures)} C. '
          'No motion attempted; temperature cutoff unchanged.')
    return 0


def run(port):
    output = (Path(__file__).resolve().parents[1] / 'calibration' / 'raw' /
              ('wrist_verify_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '.csv'))
    output.parent.mkdir(parents=True, exist_ok=True)
    passed = False
    cleanup_ok = True
    peaks = {'load': 0, 'current_raw': 0, 'error': 0}
    with CheckedBus(port, timeout=0.05) as bus, output.open('x', newline='') as log:
        writer = csv.writer(log)
        writer.writerow(['elapsed_s', 'goal', 'position', 'load_magnitude',
                         'current_raw_magnitude', 'voltage_v', 'temperature_c'])
        # No configuration or torque writes before all preflight checks pass.
        for motor in range(1, 9):
            if bus.read_byte(motor, 'torque') != 0:
                raise RuntimeError(f'ID {motor} torque is already on; stop other controllers')
        for name, expected in [('mode', 0), ('phase', 12), ('lock', 1)]:
            if bus.read_byte(SID, name) != expected:
                raise RuntimeError(f'unexpected {name}; no motion attempted')
        if bus.read(SID, 'homing') != 3290:
            raise RuntimeError('expected homing -1242 / raw 3290')
        if bus.read(SID, 'min') > LOW or bus.read(SID, 'max') < HIGH:
            raise RuntimeError('hardware position limits do not contain the test window')
        goal = bus.read(SID, 'pos')
        if not LOW + 50 <= goal <= HIGH - 50:
            raise RuntimeError(f'position {goal} is too near an edge; reposition manually with torque off')
        original_cap = bus.read(SID, 'torque_limit')
        if not 1 <= original_cap <= 1000:
            raise RuntimeError(f'unexpected torque_limit {original_cap}')

        started = time.monotonic()
        last_position = None
        last_print = 0.0

        def check():
            nonlocal last_position, last_print
            # Manufacturer feedback block: position 56..57, load 60..61,
            # voltage 62, temperature 63, current 69..70 (decimal addresses).
            frame = bus._xfer(SID, 2, [56, 15], 15)
            data = frame[5:-1]
            pos = int.from_bytes(data[0:2], 'little')
            load = int.from_bytes(data[4:6], 'little') & 0x3ff
            current = int.from_bytes(data[13:15], 'little') & 0x7fff
            voltage, temp = data[6] / 10, data[7]
            error = abs(pos - goal)
            now = time.monotonic()
            writer.writerow([round(now - started, 3), goal, pos, load, current, voltage, temp])
            log.flush()
            peaks['load'] = max(peaks['load'], load)
            peaks['current_raw'] = max(peaks['current_raw'], current)
            peaks['error'] = max(peaks['error'], error)
            if not LOW - 20 <= pos <= HIGH + 20:
                raise RuntimeError(f'position outside verification window: {pos}')
            if last_position is not None and abs(pos - last_position) > 100:
                raise RuntimeError('unexpected position jump / encoder wrap')
            last_position = pos
            if load >= LOAD_LIMIT or current >= CURRENT_RAW_LIMIT:
                raise RuntimeError(f'feedback threshold: load={load}, current_raw={current}')
            if error > 80:
                raise RuntimeError(f'tracking error {error} counts')
            if temp >= 50 or not 10.0 <= voltage <= 12.6:
                raise RuntimeError(f'voltage/temperature: {voltage} V, {temp} C')
            if now - last_print >= 1:
                print(f'goal={goal} pos={pos} load={load} current_raw={current}', flush=True)
                last_print = now
            return pos

        def move(target):
            nonlocal goal
            deadline = time.monotonic() + abs(target - goal) / (STEP / PERIOD) * 4 + 5
            anchor = last_position
            last_motion = time.monotonic()
            settled_since = None
            while True:
                if time.monotonic() > deadline:
                    raise RuntimeError(f'timeout reaching {target}')
                # Check feedback BEFORE sending another incremental command.
                pos = check()
                now = time.monotonic()
                if anchor is None or abs(pos - anchor) >= 2:
                    anchor, last_motion = pos, now
                if abs(pos - goal) <= 12:
                    last_motion = now
                elif now - last_motion > 0.6:
                    raise RuntimeError('position stalled while command remains offset')
                if goal == target and abs(pos - target) <= 8:
                    settled_since = now if settled_since is None else settled_since
                    if now - settled_since >= 0.2:
                        print(f'ARRIVED target={target}, position={pos}', flush=True)
                        return
                else:
                    settled_since = None
                if goal != target:
                    goal += max(-STEP, min(STEP, target - goal))
                    bus.write(SID, 'goal', goal, 2)
                time.sleep(PERIOD)

        try:
            check()  # includes current feedback validation before energizing
            bus.write(SID, 'goal', goal, 2)
            if bus.read(SID, 'goal') != goal:
                raise RuntimeError('initial goal readback mismatch')
            bus.write(SID, 'torque_limit', min(original_cap, OUTPUT_CAP), 2)
            if bus.read(SID, 'torque_limit') != min(original_cap, OUTPUT_CAP):
                raise RuntimeError('temporary output cap readback mismatch')
            print(f'ID 5 only; start={goal}; window={LOW}..{HIGH}; targets={plan()}', flush=True)
            bus.write(SID, 'torque', 1)
            for target in plan():
                move(target)
            passed = True
        except KeyboardInterrupt:
            print('\nINTERRUPTED; stopping torque', flush=True)
        except Exception as exc:
            print(f'\nSTOPPED: {exc}', flush=True)
        finally:
            # Repeated torque-off attempts are allowed; motion is never retried.
            off_confirmed = False
            for _ in range(3):
                try:
                    bus.write(SID, 'torque', 0)
                    if bus.read_byte(SID, 'torque') == 0:
                        off_confirmed = True
                        break
                except Exception:
                    pass
            if off_confirmed:
                print('Confirmed ID 5 torque OFF.', flush=True)
                try:
                    bus.write(SID, 'torque_limit', original_cap, 2)
                    if bus.read(SID, 'torque_limit') != original_cap:
                        raise IOError('restore readback mismatch')
                except Exception as exc:
                    cleanup_ok = False
                    print(f'Output cap restore failed: {exc}. Check torque_limit before reuse.')
            else:
                cleanup_ok = False
                print('TORQUE OFF NOT CONFIRMED: disconnect 12 V immediately!', flush=True)
        print(f'Peaks: {peaks}; CSV: {output}', flush=True)
        print('PASS: bounded motion verified; hard stops NOT tested.'
              if passed and cleanup_ok else 'NOT PASSED / incomplete; do not widen thresholds blindly.')
    return 0 if passed and cleanup_ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/cu.usbmodem5B910437361')
    parser.add_argument('--dry-run', action='store_true', help='show plan WITHOUT opening serial')
    parser.add_argument('--diagnose', action='store_true', help='read-only paired temperature samples; NO motion')
    args = parser.parse_args()
    if args.dry_run:
        print(f'ID=5; homing=-1242; measured=146..3949; test={LOW}..{HIGH}')
        print(f'Targets: {plan()}; current_raw stop={CURRENT_RAW_LIMIT}; load stop={LOAD_LIMIT}')
        return 0
    if args.diagnose:
        return diagnose(args.port)
    return run(args.port)


if __name__ == '__main__':
    raise SystemExit(main())
