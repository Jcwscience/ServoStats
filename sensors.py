import psutil
from helpers import remap
from pynvml import *
from pathlib import Path

PWM_PATH = Path("/sys/class/hwmon/hwmon5/pwm2")

def get_cpu_percent(interval: float = None) -> float:
    """Return system CPU usage percentage."""
    cpu_percent = psutil.cpu_percent(interval=interval)
    mapped_percent = remap(cpu_percent)
    return float(mapped_percent)


def get_coolant_fan_pwm():
    """
    Read PWM value (0–255) for primary coolant fans.

    Returns:
        int: PWM value between 0 and 255
    """
    try:
        value = PWM_PATH.read_text().strip()
        pwm = int(value)

        # sanity clamp (kernel should already guarantee this)
        return remap(max(0, min(255, pwm)), from_min=100, from_max=255, to_min=10, to_max=170, round_to_int=True)

    except FileNotFoundError:
        raise RuntimeError(f"PWM path not found: {PWM_PATH}")
    except ValueError:
        raise RuntimeError(f"Invalid PWM value read from {PWM_PATH}")


def get_ram_percent() -> float:
    """Return system RAM usage percentage."""
    return remap(float(psutil.virtual_memory().percent))


nvmlInit()
_GPU_HANDLE = nvmlDeviceGetHandleByIndex(0)  # first GPU


def get_gpu_utilization() -> float:
    """Return GPU utilization percentage."""
    util = nvmlDeviceGetUtilizationRates(_GPU_HANDLE)
    return remap(float(util.gpu))


def get_vram_percent() -> float:
    """Return VRAM usage percentage."""
    mem = nvmlDeviceGetMemoryInfo(_GPU_HANDLE)
    return remap(float((mem.used / mem.total) * 100.0))


import subprocess
import json

def get_coolant_temp() -> float:
    """
    Returns coolant temperature in °C from liquidctl.
    Assumes first detected device.
    """
    result = subprocess.run(
        ["liquidctl", "status", "--json"],
        capture_output=True,
        text=True,
        check=True,
    )

    data = json.loads(result.stdout)

    # liquidctl returns a list of devices
    for device in data:
        for status in device.get("status", []):
            if "temperature" in status["key"].lower():
                return remap(float(status["value"]), from_min=36, from_max=40, to_min=10, to_max=170,round_to_int=False)

    raise RuntimeError("Coolant temperature not found")