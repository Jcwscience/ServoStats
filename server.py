import asyncio
from bleak import BleakClient, BleakScanner
from helpers import remap
from sensors import *

DEVICE_NAME = "PicoServo"
CMD_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef1"

def pack(cmds):
    # cmds = [(gpio, angle), ...]
    if len(cmds) > 255:
        raise ValueError("too many cmds")
    b = bytearray([len(cmds)])
    for gpio, angle in cmds:
        if not (0 <= gpio <= 255):
            raise ValueError("gpio out of range")
        if angle < 0: angle = 0
        if angle > 180: angle = 180
        b.append(gpio & 0xFF)
        b.append(angle & 0xFF)
    return bytes(b)


async def main():
    dev = await BleakScanner.find_device_by_filter(lambda d, ad: d.name == DEVICE_NAME)
    if not dev:
        raise RuntimeError("PicoServo not found")

    async with BleakClient(dev) as client:
        # Example: GPIO0=90°, GPIO1=120°

        #await client.write_gatt_char(CMD_CHAR_UUID, pack([(0, 0)]), response=False)
        #await asyncio.sleep(1)
        while True:
            cpu_angle = int(get_cpu_percent(interval=None))
            #fan_speed = int(get_coolant_fan_pwm())
            await client.write_gatt_char(CMD_CHAR_UUID, pack([(0, cpu_angle)]), response=False)
            await asyncio.sleep(0.05)



if __name__ == "__main__":
    asyncio.run(main())