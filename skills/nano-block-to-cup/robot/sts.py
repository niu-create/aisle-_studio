"""Minimal Feetech STS3215 bus helper (scservo_sdk, 1 Mbit/s, protocol end 0 = little-endian 2-byte words).
Every read/write raises on a communication error or a servo error flag in the reply packet."""
import scservo_sdk as scs

BAUD = 1_000_000
# register map (STS3215). EEPROM = kept over power cycles (needs the lock at 55 cleared to write); RAM = lost on power off
ID = 5                 # 1 byte, EEPROM
MIN_LIMIT = 9          # 2 bytes, EEPROM, raw ticks (0..4095, 4096 ticks = 360 deg)
MAX_LIMIT = 11         # 2 bytes, EEPROM
MAX_TORQUE_EE = 16     # 2 bytes, EEPROM, 0..1000 = 0..100 %  (power-on default of TORQUE_LIMIT)
P_COEF = 21            # 1 byte, EEPROM, position loop P
TORQUE_ENABLE = 40     # 1 byte, RAM, 0 = free, 1 = holds / follows GOAL_POS
ACC = 41               # 1 byte, RAM, acceleration (0 = max)
GOAL_POS = 42          # 2 bytes, RAM, raw ticks
GOAL_SPEED = 46        # 2 bytes, RAM, ticks/s
TORQUE_LIMIT = 48      # 2 bytes, RAM, 0..1000 = 0..100 % of stall torque
LOCK = 55              # 1 byte, RAM, 1 = EEPROM write-protected
PRESENT_POS = 56       # 2 bytes, raw ticks
PRESENT_SPEED = 58     # 2 bytes, sign = bit 15
PRESENT_LOAD = 60      # 2 bytes, 0..1000 (0.1 %), sign = bit 10
PRESENT_VOLT = 62      # 1 byte, 0.1 V  (123 = 12.3 V)
PRESENT_TEMP = 63      # 1 byte, deg C
STATUS = 65            # 1 byte, error bits: 0 voltage, 1 sensor, 2 overheat, 3 overcurrent, 5 overload; 0 = OK
MOVING = 66            # 1 byte


def signed(v, bit):
    """sign-magnitude decode: bit `bit` is the sign, lower bits the magnitude (load: bit 10, speed: bit 15)"""
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


class Bus:
    def __init__(self, port):
        self.port = port
        self.ph = scs.PortHandler(port)
        self.pk = scs.PacketHandler(0)

    def __enter__(self):
        if not self.ph.openPort(): raise RuntimeError(f'cannot open {self.port}')
        if not self.ph.setBaudRate(BAUD): raise RuntimeError(f'cannot set {BAUD} on {self.port}')
        return self

    def __exit__(self, *a):
        self.ph.closePort()

    def _ok(self, res, err, what):
        if res != scs.COMM_SUCCESS: raise RuntimeError(f'{self.port} {what}: {self.pk.getTxRxResult(res)}')
        if err: raise RuntimeError(f'{self.port} {what}: servo error {self.pk.getRxPacketError(err)}')

    def ping(self, i):
        model, res, _ = self.pk.ping(self.ph, i)
        return model if res == scs.COMM_SUCCESS else None

    def r1(self, i, a):
        v, res, err = self.pk.read1ByteTxRx(self.ph, i, a); self._ok(res, err, f'read id{i} @{a}'); return v

    def r2(self, i, a):
        v, res, err = self.pk.read2ByteTxRx(self.ph, i, a); self._ok(res, err, f'read id{i} @{a}'); return v

    def w1(self, i, a, v):
        res, err = self.pk.write1ByteTxRx(self.ph, i, a, int(v)); self._ok(res, err, f'write id{i} @{a}={v}')

    def w2(self, i, a, v):
        res, err = self.pk.write2ByteTxRx(self.ph, i, a, int(v)); self._ok(res, err, f'write id{i} @{a}={v}')

    def state(self, i):
        return dict(pos=self.r2(i, PRESENT_POS), lo=self.r2(i, MIN_LIMIT), hi=self.r2(i, MAX_LIMIT),
                    load=signed(self.r2(i, PRESENT_LOAD), 10), temp=self.r1(i, PRESENT_TEMP), volt=self.r1(i, PRESENT_VOLT),
                    err=self.r1(i, STATUS), torque=self.r1(i, TORQUE_ENABLE), tlimit=self.r2(i, TORQUE_LIMIT))
