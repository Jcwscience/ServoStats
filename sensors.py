import asyncio
import json
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

import psutil
from pynvml import (
    nvmlInit,
    nvmlDeviceGetHandleByIndex,
    nvmlDeviceGetUtilizationRates,
    nvmlDeviceGetMemoryInfo,
)

PWM_PATH = Path("/sys/class/hwmon/hwmon5/pwm2")


# -----------------------------
# Safer remap
# -----------------------------

def remap(
    value: float,
    from_min: float = 0,
    from_max: float = 100,
    to_min: float = 10,
    to_max: float = 160,
    round_to_int: bool = True,
    clamp: bool = True,
    reverse: bool = True,
    noise_floor: Optional[float] = None,
):
    if from_max == from_min:
        raise ValueError("remap(): from_max == from_min (zero span)")

    v = float(value)
    if clamp:
        lo = min(from_min, from_max)
        hi = max(from_min, from_max)
        if v < lo:
            v = lo
        elif v > hi:
            v = hi

    if noise_floor is not None and abs(v) < noise_floor:
        v = 0.0

    scaled = (v - from_min) / (from_max - from_min)
    if reverse:
        scaled = 1.0 - scaled
    out = to_min + scaled * (to_max - to_min)

    if round_to_int:
        return int(round(out))
    return float(out)


# -----------------------------
# Filters (PC-side)
# -----------------------------

class EMA:
    """Exponential moving average with real dt-based alpha."""
    def __init__(self, tau_s: float = 1.0, initial: Optional[float] = None):
        self.tau = float(tau_s)
        self.y = initial
        self.t_last: Optional[float] = None

    def update(self, x: float) -> float:
        now = time.monotonic()
        x = float(x)

        if self.t_last is None:
            self.t_last = now
            self.y = x if self.y is None else float(self.y)
            return self.y

        dt = now - self.t_last
        self.t_last = now
        alpha = dt / (self.tau + dt)
        self.y = self.y + alpha * (x - self.y)
        return self.y


class Slew:
    """Limit how fast the value can change (units per second)."""
    def __init__(self, max_rate_per_s: float = 100.0, initial: Optional[float] = None):
        self.rate = float(max_rate_per_s)
        self.y = initial
        self.t_last: Optional[float] = None

    def update(self, x: float) -> float:
        now = time.monotonic()
        x = float(x)

        if self.t_last is None:
            self.t_last = now
            self.y = x if self.y is None else float(self.y)
            return self.y

        dt = now - self.t_last
        self.t_last = now
        max_step = self.rate * dt

        if x > self.y + max_step:
            self.y += max_step
        elif x < self.y - max_step:
            self.y -= max_step
        else:
            self.y = x
        return self.y


# -----------------------------
# Sensor channel wrapper
# -----------------------------

@dataclass
class Channel:
    """
    A sensor channel that outputs an angle (float or int).
    - read_raw: returns raw value (e.g., cpu %, temp °C)
    - map_fn: maps raw -> angle (float)
    - ema_tau: smooth noise (seconds). None disables.
    - slew_rate: limit angle change speed (deg/s). None disables.
    - deadband: minimum change in degrees to emit a new angle
    - min_period_s: don't emit faster than this
    - threaded: run read_raw in a background thread (for blocking calls)
    """
    name: str
    read_raw: Callable[[], float]
    map_fn: Callable[[float], float]
    ema_tau: Optional[float] = 1.0
    slew_rate: Optional[float] = None
    deadband: float = 1.0
    min_period_s: float = 0.0
    threaded: bool = False

    def __post_init__(self):
        self._ema = EMA(self.ema_tau) if self.ema_tau else None
        self._slew = Slew(self.slew_rate) if self.slew_rate else None
        self._last_emit: Optional[float] = None
        self._last_emit_f: Optional[float] = None
        self._carry = 0.0
        self._last_emit_t: float = 0.0

    async def update(self) -> Optional[int]:
        # Read raw (optionally in thread)
        if self.threaded:
            raw = await asyncio.to_thread(self.read_raw)
        else:
            raw = self.read_raw()

        # Map to angle (float)
        angle = float(self.map_fn(float(raw)))

        # Smooth
        if self._ema:
            angle = self._ema.update(angle)
        if self._slew:
            angle = self._slew.update(angle)

        # Rate limit emissions
        now = time.monotonic()
        if self.min_period_s and (now - self._last_emit_t) < self.min_period_s:
            return None

        # Deadband on *float* movement to avoid "hold then jump" at slow changes
        if self._last_emit_f is not None and abs(angle - self._last_emit_f) < float(self.deadband):
            return None
        # Fractional carry: preserves sub-degree motion over time
        angle_with_carry = angle + self._carry
        angle_i = int(round(angle_with_carry))
        self._carry = angle_with_carry - angle_i
        angle_i = int(round(angle))

        self._last_emit = angle_i
        self._last_emit_f = angle
        self._last_emit_t = now
        return angle_i


# -----------------------------
# Your sensors (raw getters)
# -----------------------------

def cpu_percent_raw() -> float:
    # interval=None returns % since last call; keep a consistent loop cadence
    return float(psutil.cpu_percent(interval=None))


def ram_percent_raw() -> float:
    return float(psutil.virtual_memory().percent)


def coolant_fan_pwm_raw() -> float:
    value = PWM_PATH.read_text().strip()
    pwm = int(value)
    return float(max(0, min(255, pwm)))


# NVML init once
nvmlInit()
_GPU_HANDLE = nvmlDeviceGetHandleByIndex(0)


def gpu_util_raw() -> float:
    util = nvmlDeviceGetUtilizationRates(_GPU_HANDLE)
    return float(util.gpu)


def vram_percent_raw() -> float:
    mem = nvmlDeviceGetMemoryInfo(_GPU_HANDLE)
    return float((mem.used / mem.total) * 100.0)


def coolant_temp_raw() -> float:
    # Blocking call: run this in a thread via Channel(threaded=True)
    result = subprocess.run(
        ["liquidctl", "status", "--json"],
        capture_output=True,
        text=True,
        check=True,
    )
    data = json.loads(result.stdout)
    for device in data:
        for status in device.get("status", []):
            if "temperature" in status["key"].lower():
                return float(status["value"])
    raise RuntimeError("Coolant temperature not found")


# -----------------------------
# Mapping functions (raw -> angle)
# -----------------------------

def map_percent_to_angle(pct: float) -> float:
    return float(remap(pct, from_min=0, from_max=100, to_min=15, to_max=160, round_to_int=False, noise_floor=10.0))


def map_pwm_to_angle(pwm: float) -> float:
    return float(remap(pwm, from_min=100, from_max=255, to_min=15, to_max=160, round_to_int=False, noise_floor=10.0))


def map_temp_to_angle_c(temp_c: float) -> float:
    # You had 36..40 mapped; keep it, but unclamped temp can be surprising.
    return float(remap(temp_c, from_min=36, from_max=41, to_min=10, to_max=170, round_to_int=False))


# -----------------------------
# Factory: build channels you can iterate
# -----------------------------

def make_default_channels():
    """
    Returns a dict of named channels. Tweak EMA/slew/deadband per signal.
    """
    # Prime psutil so first cpu_percent isn't weird
    psutil.cpu_percent(interval=None)

    return {
        "cpu": Channel(
            name="cpu",
            read_raw=cpu_percent_raw,
            map_fn=map_percent_to_angle,
            ema_tau=0.25,
            slew_rate=170.0,
            deadband=0.2,        # IMPORTANT: don't quantize-hold
            min_period_s=0.02,   # 50 Hz max emits
        ),
        "ram": Channel(
            name="ram",
            read_raw=ram_percent_raw,
            map_fn=map_percent_to_angle,
            ema_tau=1.5,
            slew_rate=80.0,
            deadband=1.0,
            min_period_s=0.10,
        ),
        "gpu": Channel(
            name="gpu",
            read_raw=gpu_util_raw,
            map_fn=map_percent_to_angle,
            ema_tau=0.2,
            slew_rate=140.0,
            deadband=0.2,
            min_period_s=0.02,
        ),
        "vram": Channel(
            name="vram",
            read_raw=vram_percent_raw,
            map_fn=map_percent_to_angle,
            ema_tau=1.5,
            slew_rate=60.0,
            deadband=1.0,
            min_period_s=0.10,
        ),
        "coolant_pwm": Channel(
            name="coolant_pwm",
            read_raw=coolant_fan_pwm_raw,
            map_fn=map_pwm_to_angle,
            ema_tau=0.8,
            slew_rate=120.0,
            deadband=1.0,
            min_period_s=0.10,
        ),
        "coolant_temp": Channel(
            name="coolant_temp",
            read_raw=coolant_temp_raw,
            map_fn=map_temp_to_angle_c,
            ema_tau=3.0,
            slew_rate=5.0,
            deadband=1.0,
            min_period_s=0.50,     # liquid temps change slowly; don't spam
            threaded=True,         # liquidctl is blocking
        ),
    }