"""Two PCA9685s on one explicit I2C bus; pulse targets are microseconds, not angles.

Registers: NXP PCA9685 rev.4 sections 7.3.1..7.3.5. No I/O in constructor.
"""
import math
import time
from actuator_sink import ActuatorFault, number
from joint_names import JOINTS, select_joints

MODE1, MODE2, LED0, ALL_OFF_H, PRE_SCALE = 0x00, 0x01, 0x06, 0xFD, 0xFE


def open_bus(bus_number):
    from smbus2 import SMBus  # optional, only needed on the target
    return SMBus(bus_number)


class Pca9685Backend:
    def __init__(self, *, bus_number, addresses, frequency_hz, oscillator_hz=25_000_000,
                 bus_factory=open_bus, joints=JOINTS):
        if type(bus_number) is not int or bus_number < 0:
            raise ValueError('explicit nonnegative I2C bus number required')
        if not isinstance(addresses, dict) or len(addresses) != 2 or any(
                not isinstance(k, str) or not k.strip() or type(v) is not int
                or not 0x40 <= v <= 0x77 or v == 0x70 for k, v in addresses.items()):
            raise ValueError('two named hardware addresses 0x40..0x77 excluding All Call 0x70 required')
        if len(set(addresses.values())) != 2:
            raise ValueError('addresses must differ')
        if not number(frequency_hz) or not number(oscillator_hz) or frequency_hz <= 0 or oscillator_hz <= 0:
            raise ValueError('positive finite frequency and oscillator required')
        ratio = oscillator_hz / (4096 * frequency_hz)
        if not math.isfinite(ratio) or not 3.5 <= ratio < 256.5:
            raise ValueError('frequency outside supported prescaler range')
        self.joints = select_joints(joints)
        self.prescale = math.floor(ratio + .5) - 1
        self.actual_frequency_hz = oscillator_hz / (4096 * (self.prescale + 1))
        self.addresses = dict(addresses)
        self.bus_number, self.bus_factory = bus_number, bus_factory
        self.bus = None
        self.initialized = self.armed = False
        self.fault = ''

    def _bus(self):
        if self.bus is None:
            self.bus = self.bus_factory(self.bus_number)
        return self.bus

    def probe(self):
        """Only read MODE1/MODE2/PRE_SCALE at the two addresses. No PWM writes.

        Register responses do not establish device identity or wiring correctness.
        """
        return {name: {reg: self._bus().read_byte_data(address, reg)
                       for reg in (MODE1, MODE2, PRE_SCALE)}
                for name, address in self.addresses.items()}

    def disable_all(self):
        self.armed = False
        errors = []
        for address in self.addresses.values():
            try:
                self._bus().write_byte_data(address, ALL_OFF_H, 0x10)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            self.fault = 'disable not confirmed: ' + '; '.join(errors)
            raise ActuatorFault(self.fault)

    def _fail(self, exc):
        self.armed = self.initialized = False
        self.fault = str(exc)
        try:
            self.disable_all()
        except Exception as disable_error:
            raise ActuatorFault(self.fault) from disable_error
        raise ActuatorFault(self.fault) from exc

    def initialize(self, *, authorized=False):
        if authorized is not True:
            raise ActuatorFault('explicit initialization authorization required')
        self.armed = self.initialized = False
        try:
            registers = self.probe()
            if any(row[MODE1] & 0x40 for row in registers.values()):
                raise ValueError('external clock configured; power-cycle and verify internal oscillator')
            self.disable_all()
            for address in self.addresses.values():
                bus = self._bus()
                bus.write_byte_data(address, MODE1, 0x30)  # SLEEP + auto increment, no All Call
                bus.write_byte_data(address, PRE_SCALE, self.prescale)
                bus.write_byte_data(address, MODE2, 0x04)  # non-inverted totem pole, change on STOP
                bus.write_byte_data(address, MODE1, 0x20)  # internal oscillator awake, AI
            time.sleep(.0005)  # NXP oscillator wake-up delay
            self.disable_all()
        except Exception as exc:
            self._fail(exc)
        self.fault = ''
        self.initialized = True

    def arm(self, *, authorized=False):
        if authorized is not True or not self.initialized or self.fault:
            raise ActuatorFault('initialize/recover and explicit backend authorization required')
        self.armed = True

    def write_frame(self, frame):
        if not self.armed or not self.initialized or self.fault:
            raise ActuatorFault('backend disabled; explicit initialization/arm required')
        try:
            if len(frame) != len(self.joints) or {t.joint for t in frame} != set(self.joints):
                raise ValueError('pulse targets must match selected joints')
            encoded, endpoints = [], set()
            for target in frame:
                if target.board not in self.addresses or type(target.channel) is not int or not 0 <= target.channel < 16:
                    raise ValueError('unknown board/channel')
                endpoint = (target.board, target.channel)
                if endpoint in endpoints:
                    raise ValueError('duplicate board/channel')
                endpoints.add(endpoint)
                if not number(target.pulse_us) or target.pulse_us <= 0:
                    raise ValueError('positive calibrated microseconds required')
                value = target.pulse_us * self.actual_frequency_hz * 4096 / 1e6
                if not math.isfinite(value) or not .5 <= value < 4095.5:
                    raise ValueError('pulse outside 1..4095 counts')
                ticks = math.floor(value + .5)
                encoded.append((self.addresses[target.board], LED0 + 4 * target.channel,
                                [0, 0, ticks & 255, ticks >> 8]))
            for address, register, data in encoded:
                self._bus().write_i2c_block_data(address, register, data)
        except Exception as exc:
            self._fail(exc)

    def close(self):
        try:
            if self.bus is not None and self.initialized:
                self.disable_all()
        finally:
            if self.bus is not None:
                self.bus.close()
                self.bus = None
            self.armed = self.initialized = False
