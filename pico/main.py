import time
import struct
from machine import Pin, PWM
import bluetooth

# BLE IRQ event codes (MicroPython)
_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3

# UUIDs
_SERVO_SERVICE_UUID = bluetooth.UUID("12345678-1234-5678-1234-56789abcdef0")
_CMD_CHAR_UUID      = bluetooth.UUID("12345678-1234-5678-1234-56789abcdef1")
_CMD_CHAR_FLAGS     = bluetooth.FLAG_WRITE | bluetooth.FLAG_WRITE_NO_RESPONSE

_SETTINGS_CHAR_UUID  = bluetooth.UUID("12345678-1234-5678-1234-56789abcdef2")
_SETTINGS_CHAR_FLAGS = bluetooth.FLAG_WRITE | bluetooth.FLAG_WRITE_NO_RESPONSE

_SERVICES = (
    (_SERVO_SERVICE_UUID, (
        (_CMD_CHAR_UUID, _CMD_CHAR_FLAGS),
        (_SETTINGS_CHAR_UUID, _SETTINGS_CHAR_FLAGS),
    )),
)

def advertising_payload(name=None, services=None):
    payload = bytearray()
    def _append(ad_type, value):
        payload.extend(struct.pack("BB", len(value) + 1, ad_type) + value)
    if name:
        _append(0x09, name.encode())
    if services:
        for uuid in services:
            b = bytes(uuid)
            if len(b) == 16:
                _append(0x07, b)
            elif len(b) == 2:
                _append(0x03, b)
    return payload

class Servo:
    def __init__(self, gpio, freq=50, min_us=500, max_us=2500):

        self.gpio = gpio
        self.freq = freq
        self.min_us = min_us
        self.max_us = max_us
        self.pwm = PWM(Pin(gpio))
        self.pwm.freq(freq)

    def _us_to_duty_u16(self, pulse_us):
        period_us = 1_000_000 // self.freq
        return int((pulse_us * 65535) // period_us)

    def write_angle(self, angle):
        if angle < 0: angle = 0
        if angle > 180: angle = 180
        pulse_us = self.min_us + (self.max_us - self.min_us) * angle // 180
        self.pwm.duty_u16(self._us_to_duty_u16(pulse_us))

class PicoServoBLE:
# motion parameters
    UPDATE_MS = 20          # 50 Hz update
    MAX_VEL_DPS  = 240.0    # top speed (deg/sec)
    MAX_ACC_DPS2 = 1200.0   # accel/decel limit (deg/sec^2)  <-- smoothing knob
    DEADBAND  = 0.5         # smaller now; we’ll settle smoothly

    def __init__(self, name="PicoServo"):
        self.MIN_ANGLE = 10
        self.MAX_ANGLE = 170
        self.allowed_gpio = set(range(0, 29))
        self.vel = {}  # gpio -> float (deg/sec)

        # per-gpio state
        self.servos = {}          # gpio -> Servo
        self.target = {}          # gpio -> float
        self.actual = {}          # gpio -> float

        # mailbox for latest packet (set by IRQ, consumed by main loop)
        self._rx_pending = False
        self._rx_buf = b""
        self._rx_settings_pending = False
        self._rx_settings_buf = b""

        # BLE init
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        self.ble.irq(self._irq)

        ((self.cmd_handle, self.settings_handle),) = self.ble.gatts_register_services(_SERVICES)
        self._payload = advertising_payload(name=name, services=[_SERVO_SERVICE_UUID])
        self._advertise()

    def _advertise(self, interval_us=250_000):
        self.ble.gap_advertise(None)
        self.ble.gap_advertise(interval_us, adv_data=self._payload)
        print("Advertising...")

    def _get_servo(self, gpio):
        s = self.servos.get(gpio)
        if s is None:
            s = Servo(gpio)
            self.servos[gpio] = s
            self.target[gpio] = 90.0
            self.actual[gpio] = 90.0
            self.vel[gpio]    = 0.0
            s.write_angle(90)
            print("Servo init on GPIO", gpio)
        return s
    
    

    # ----- BLE IRQ: keep it short -----
    def _irq(self, event, data):

        
        if event == _IRQ_CENTRAL_CONNECT:
            print("Connected")

        elif event == _IRQ_CENTRAL_DISCONNECT:
            print("Disconnected")
            self._advertise()

        elif event == _IRQ_GATTS_WRITE:
            conn_handle, value_handle = data
            if value_handle == self.cmd_handle:
                self._rx_buf = self.ble.gatts_read(self.cmd_handle)
                self._rx_pending = True
            elif value_handle == self.settings_handle:
                self._rx_settings_buf = self.ble.gatts_read(self.settings_handle)
                self._rx_settings_pending = True

    # ----- packet parsing (normal context) -----
    def process_pending_packet(self):
        if not self._rx_pending:
            return
        self._rx_pending = False
        raw = self._rx_buf

        if not raw:
            return
        n = raw[0]
        expected = 1 + 2 * n
        if len(raw) != expected:
            # print("Bad packet len", len(raw), "expected", expected)
            return

        idx = 1
        for _ in range(n):
            gpio = raw[idx]
            angle = raw[idx + 1]

            gpio = raw[idx]
            angle = raw[idx + 1]
            idx += 2

            if gpio not in self.allowed_gpio:
                continue
            if angle > self.MAX_ANGLE: angle = self.MAX_ANGLE
            if angle < self.MIN_ANGLE: angle = self.MIN_ANGLE

            self._get_servo(gpio)         # ensure created
            self.target[gpio] = float(angle)

    def process_pending_settings(self):
        if not self._rx_settings_pending:
            return
        self._rx_settings_pending = False
        raw = self._rx_settings_buf
        if not raw:
            return
        if len(raw) % 3 != 0:
            return  # bad packet

        for i in range(0, len(raw), 3):
            pid = raw[i]
            val = raw[i+1] | (raw[i+2] << 8)

            # Param IDs (you can add more)
            if pid == 1:      # MAX_VEL_DPS
                self.MAX_VEL_DPS = float(val)
            elif pid == 2:    # MAX_ACC_DPS2
                self.MAX_ACC_DPS2 = float(val)
            elif pid == 3:    # DEADBAND * 10  (e.g. send 5 -> 0.5 deg)
                self.DEADBAND = float(val) / 10.0
            elif pid == 4:    # MIN_ANGLE clamp
                self.MIN_ANGLE = int(val)
            elif pid == 5:    # MAX_ANGLE clamp
                self.MAX_ANGLE = int(val)

    # ----- motion update loop -----
    def update_servos(self, dt_s):
        max_v = self.MAX_VEL_DPS
        max_a = self.MAX_ACC_DPS2

        for gpio, servo in self.servos.items():
            tgt = self.target.get(gpio, 90.0)
            pos = self.actual.get(gpio, tgt)
            vel = self.vel.get(gpio, 0.0)

            err = tgt - pos
            if abs(err) <= self.DEADBAND and abs(vel) < 1e-3:
                # close enough and basically stopped
                self.actual[gpio] = tgt
                self.vel[gpio] = 0.0
                servo.write_angle(int(tgt + 0.5))
                continue

            # Desired direction (+1 or -1)
            dir = 1.0 if err > 0 else -1.0

            # How fast can we be going and still stop at the target?
            # stop_dist = v^2 / (2a)  => v_stop = sqrt(2a * |err|)
            v_stop = (2.0 * max_a * abs(err)) ** 0.5

            # Pick a desired speed: never exceed max_v, and slow down as we approach target
            v_des = dir * min(max_v, v_stop)

            # Ramp current velocity toward desired velocity with acceleration limit
            dv_max = max_a * dt_s
            dv = v_des - vel
            if dv > dv_max:
                vel += dv_max
            elif dv < -dv_max:
                vel -= dv_max
            else:
                vel = v_des

            # Integrate position
            pos += vel * dt_s

            # If we crossed the target, clamp exactly onto it and stop
            if (tgt - pos) * err < 0:
                pos = tgt
                vel = 0.0

            self.actual[gpio] = pos
            self.vel[gpio] = vel
            servo.write_angle(int(pos + 0.5))

def main():
    dev = PicoServoBLE()

    last = time.ticks_ms()
    acc = 0

    while True:
        # 1) handle BLE writes (fast)
        dev.process_pending_settings()
        dev.process_pending_packet()

        # 2) timebase for smooth motion
        now = time.ticks_ms()
        dt = time.ticks_diff(now, last)
        last = now
        acc += dt

        # 3) fixed-rate servo updates (50 Hz)
        while acc >= dev.UPDATE_MS:
            dev.update_servos(dev.UPDATE_MS / 1000.0)
            acc -= dev.UPDATE_MS

        # Tiny sleep to avoid pegging CPU; BLE still works fine.
        time.sleep_ms(1)

main()