"""Read-only pre-flight check before any arm/base motion. Never writes a servo register, never enables torque.
usage: python3 preflight.py            (exit code 0 = all PASS, 1 = at least one FAIL; WARN does not fail)
Checks, in order:
  1 serial boards: every /dev/serial/by-id/usb-1a86_* answers; arm boards answer IDs 1-6, the base board 7-9
  2 ARM_A_PORT / ARM_B_PORT (env or the defaults in arm_state.py) exist, are arm boards and are two different boards
  3 nobody holds a serial port (fuser), no other controller runs, the arm lock is free, /tmp/dora_stop is absent
  4 all 12 arm servos: temperature < 45 C, voltage 11.5-12.9 V, status 0, position inside the EEPROM limits
    (a reading out of range is re-read 3 times and the median is used: single-read register glitches are common)
  5 report torque enable and torque limit (B arm boots with torque on and limit 100 = 10 %: WARN, dual_show.py handles it)"""
import glob, os, subprocess, fcntl
import sts

PORTS = {'A': os.environ.get('ARM_A_PORT', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00'),
         'B': os.environ.get('ARM_B_PORT', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015346-if00')}
fails = []
def res(ok, what, warn=False):
    tag = 'PASS' if ok else ('WARN' if warn else 'FAIL')
    if not ok and not warn: fails.append(what)
    print(f'[{tag}] {what}')

# 3a first: do not even ping a port somebody else is using
busy = {}
for p in sorted(glob.glob('/dev/serial/by-id/usb-1a86_*')):
    r = subprocess.run(['fuser', os.path.realpath(p)], capture_output=True, text=True)
    busy[p] = r.stdout.strip()
    res(not busy[p], f'port free: {p.split("Serial_")[-1][:10]} ({os.path.realpath(p)})' + (f' -> held by pid {busy[p]}' if busy[p] else ''))

# 1 boards
kinds = {}
for p in sorted(glob.glob('/dev/serial/by-id/usb-1a86_*')):
    sn = p.split('Serial_')[-1].split('-if')[0]
    if busy.get(p): kinds[p] = 'busy'; continue
    try:
        with sts.Bus(p) as b: ids = [i for i in range(1, 12) if b.ping(i) is not None]
    except Exception as e:
        res(False, f'board {sn}: cannot open ({e})'); kinds[p] = 'error'; continue
    kinds[p] = 'arm' if set(range(1, 7)) <= set(ids) else 'base' if ids and min(ids) >= 7 else 'unknown'
    print(f'       board {sn}: ids {ids} -> {kinds[p]}')
res(sum(k == 'arm' for k in kinds.values()) == 2, f'exactly 2 arm boards found ({sum(k == "arm" for k in kinds.values())})')
res(sum(k == 'base' for k in kinds.values()) == 1, f'exactly 1 base board found ({sum(k == "base" for k in kinds.values())})', warn=True)

# 2 configured arm ports
for k, p in PORTS.items():
    res(os.path.exists(p), f'ARM_{k}_PORT exists: {p}')
    res(kinds.get(p) == 'arm', f'ARM_{k}_PORT is an arm board (got {kinds.get(p)})')
res(os.path.realpath(PORTS['A']) != os.path.realpath(PORTS['B']), 'ARM_A_PORT and ARM_B_PORT are different boards')

# 3 other controllers, lock, stop file
ps = subprocess.run(['ps', '-eo', 'pid,args'], capture_output=True, text=True).stdout.splitlines()
others = [l.strip() for l in ps if any(x in l for x in ('dora ', 'dora_motion', 'dual_show', 'pose.py', 'drive.py', 'runtime.py', 'controller.py', 'joint_probe'))
          and 'preflight' not in l and 'grep' not in l]
res(not others, 'no other controller process' + ''.join('\n         ' + o for o in others))
try:
    L = open('/tmp/newbot_arm.lock', 'a'); fcntl.flock(L, fcntl.LOCK_EX | fcntl.LOCK_NB); fcntl.flock(L, fcntl.LOCK_UN); free = True
except OSError: free = False
res(free, 'arm lock /tmp/newbot_arm.lock is free')
res(not os.path.exists('/tmp/dora_stop'), '/tmp/dora_stop absent (if present: someone asked to stop - find out who before deleting it)')

# 4/5 servo health
def med(b, i, a): return sorted(b.r1(i, a) for _ in range(3))[1]
arms_filter = os.environ.get('PREFLIGHT_ARMS', 'AB')
for k, p in PORTS.items():
    if kinds.get(p) != 'arm' or k not in arms_filter: continue
    with sts.Bus(p) as b:
        for i in range(1, 7):
            s = b.state(i)
            if not 0 < s['temp'] < 45: s['temp'] = med(b, i, sts.PRESENT_TEMP)
            if not 115 <= s['volt'] <= 129: s['volt'] = med(b, i, sts.PRESENT_VOLT)
            print(f'       {k} j{i} pos {s["pos"]:4d} limits {s["lo"]}..{s["hi"]} temp {s["temp"]} volt {s["volt"]/10:.1f} '
                  f'status {s["err"]} torque_on {s["torque"]} torque_limit {s["tlimit"]}')
            res(0 < s['temp'] < 45, f'{k} j{i} temperature {s["temp"]} C < 45')
            res(115 <= s['volt'] <= 129, f'{k} j{i} voltage {s["volt"]/10:.1f} V in 11.5..12.9')
            res(s['err'] == 0, f'{k} j{i} status register 0 (got {s["err"]})')
            res(s['lo'] <= s['pos'] <= s['hi'], f'{k} j{i} position inside EEPROM limits')
            if s['torque'] or s['tlimit'] < 120:
                res(False, f'{k} j{i} torque_on={s["torque"]} torque_limit={s["tlimit"]} (dual_show.py sets/restores the limit itself)', warn=True)
print('\nRESULT:', 'ALL PASS' if not fails else f'{len(fails)} FAIL -> do not move the robot; see docs/dual-arm-demo.md section 0.2')
raise SystemExit(1 if fails else 0)
