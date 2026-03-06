import asyncio
from bleak import BleakClient, BleakScanner
from sensors import make_default_channels

channels = make_default_channels()

DEVICE_NAME = "PicoServo"

CMD_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef1"
SETTINGS_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef2"


def build_packet(commands):
    """
    Build packet for PicoServoBLE:
      commands = [(gpio, angle), ...]
      Packet = [n][gpio1][angle1][gpio2][angle2]...

    Notes:
      - gpio must fit in 0..255 (Pico uses 0..28)
      - angle is clamped 0..180 (Pico clamps again to MIN/MAX)
    """
    cmds = list(commands)
    if len(cmds) > 255:
        raise ValueError("Too many commands in one packet (max 255).")

    b = bytearray()
    b.append(len(cmds) & 0xFF)

    for gpio, angle in cmds:
        g = int(gpio) & 0xFF
        a = int(angle)
        if a < 0:
            a = 0
        elif a > 180:
            a = 180
        b.append(g)
        b.append(a & 0xFF)

    return bytes(b)


async def send_multiple_servos(client, commands, *, response=False):
    """
    Send multiple (gpio, angle) updates in one BLE write.

    Args:
      client: BleakClient (connected)
      commands: iterable of (gpio, angle)
      response: True -> write-with-response, False -> write-without-response
    """
    packet = build_packet(commands)
    await client.write_gatt_char(CMD_CHAR_UUID, packet, response=response)

def build_settings(params):
    """
    params = [(param_id, value_u16), ...]
    Packet is [id][lo][hi] repeating
    """
    b = bytearray()
    for pid, val in params:
        val = int(val) & 0xFFFF
        b.append(pid & 0xFF)
        b.append(val & 0xFF)
        b.append((val >> 8) & 0xFF)
    return bytes(b)

async def send_settings(client, params):
    pkt = build_settings(params)
    await client.write_gatt_char(SETTINGS_CHAR_UUID, pkt, response=False)

async def find_device():
    print("Scanning for PicoServo...")
    devices = await BleakScanner.discover()

    for d in devices:
        if d.name == DEVICE_NAME:
            print("Found:", d.address)
            return d.address

    return None


async def send_servo(client, gpio, angle):
    packet = build_packet([(gpio, angle)])
    await client.write_gatt_char(CMD_CHAR_UUID, packet, response=False)


async def sweep(client, gpio):
    for a in range(10, 170, 4):
        await send_servo(client, gpio, a)
        await asyncio.sleep(0.03)

    for a in range(170, 10, -4):
        await send_servo(client, gpio, a)
        await asyncio.sleep(0.03)


async def smooth(client, gpio):
    # send one target, then wait while it moves
    await send_servo(client, gpio=gpio, angle=140)
    await asyncio.sleep(0.6)
    await send_servo(client, gpio=gpio, angle=40)   # interrupts mid-motion smoothly now

async def main():
    GPIO_MAP = {
        "cpu": 0,
        #"ram": 0,
        "gpu": 1,
        #"vram": 0,
        #"coolant_temp": 0,
        }

    addr = await find_device()

    if not addr:
        print("Device not found")
        return

    async with BleakClient(addr) as client:
        print("Connected")

        # # center servo
        #await send_servo(client, 1, 90)
        #await asyncio.sleep(10)
        await send_settings(client, [
            (1, 180),   # MAX_VEL_DPS
            (2, 10000),   # MAX_ACC_DPS2
            (3, 2),     # DEADBAND=0.2 deg
            (4, 10),    # MIN_ANGLE
            (5, 160),   # MAX_ANGLE
        ])
        while True:
            cmds = []
            for name, ch in channels.items():
                if name not in GPIO_MAP:
                    continue
                angle = await ch.update()
                if angle is not None:
                    cmds.append((GPIO_MAP[name], angle))

            if cmds:
                await send_multiple_servos(client, cmds)  # your existing BLE sender

            await asyncio.sleep(0.02)  # 50 Hz loop cadence

        # multi-servo example
        #packet = build_packet([(0, 45), (1, 135)])
        #await client.write_gatt_char(CMD_CHAR_UUID, packet, response=False)

        # sweep test
        #await sweep(client, 0)

        #await send_servo(client, 0, 90)

    print("Disconnected")


asyncio.run(main())