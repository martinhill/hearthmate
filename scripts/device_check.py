# Wiring check for a Hearthmate board. Runs ON the device, sent over the serial REPL by
# `scripts/new_device.py check`; not part of the firmware. Uses only CircuitPython built-ins, so
# it works on a bare board before any library is installed. It never moves the motor.
#
# SOAK (seconds of repeated reads) and ABSENT (names of parts not connected) are prepended by
# new_device.py.
import time
import analogio
import board
import busio
import digitalio
import microcontroller

DEVICES = {0x33: "MLX90640 camera", 0x36: "AS5600 encoder", 0x60: "motor FeatherWing"}
failures = []


def report(ok, text):
    print("ok  " if ok else "FAIL", text)
    if not ok:
        failures.append(text)


def read(i2c, address, register, count):
    "Read count bytes at the register (bytes) of the device"
    buffer = bytearray(count)
    i2c.writeto_then_readfrom(address, register, buffer)
    return buffer


print("reset reason:", microcontroller.cpu.reset_reason)

# The STEMMA QT port and the NeoPixel are powered through this pin
try:
    power = digitalio.DigitalInOut(board.NEOPIXEL_I2C_POWER)
    power.switch_to_output(value=True)
except ValueError:
    pass  # already claimed, and on, by CircuitPython
time.sleep(1)

found = []
for frequency in (100000, 400000):
    try:
        i2c = busio.I2C(board.SCL, board.SDA, frequency=frequency)
    except (RuntimeError, ValueError) as e:
        # e.g. no pull-ups: nothing connected or powered
        report(False, "I2C bus at %d kHz: %s" % (frequency // 1000, e))
        continue
    i2c.try_lock()
    found = i2c.scan()
    print("I2C scan at %d kHz: %s" % (frequency // 1000, [hex(a) for a in found]))
    for address, name in DEVICES.items():
        if address not in found and any(part in name for part in ABSENT):
            print("skip", name)
            continue
        report(address in found, "%s (%s) at %d kHz" % (name, hex(address), frequency // 1000))

    if 0x36 in found:
        status = read(i2c, 0x36, b"\x0b", 1)[0]
        gain = read(i2c, 0x36, b"\x1a", 1)[0]
        angle = read(i2c, 0x36, b"\x0c", 2)
        print("AS5600: raw angle %d, AGC %d, status %s" % (
            (angle[0] & 0x0F) << 8 | angle[1], gain, hex(status)))
        report(status & 0x20, "AS5600 magnet detected")
        if status & 0x18:
            print("     magnet too", "strong" if status & 0x08 else "weak")

    # Repeated reads: every error or changed EEPROM byte is a wiring or power problem
    errors = {address: 0 for address in DEVICES if address in found}
    reads = 0
    reference = None
    angles = []
    end = time.monotonic() + SOAK / 2
    while errors and time.monotonic() < end:
        reads += 1
        for address in errors:
            try:
                if address == 0x33:
                    # 64 bytes of the camera's EEPROM (0x2400), which must never change
                    data = bytes(read(i2c, address, b"\x24\x00", 64))
                    reference = reference or data
                    if data != reference:
                        errors[address] += 1
                elif address == 0x36:
                    data = read(i2c, address, b"\x0c", 2)
                    angles.append((data[0] & 0x0F) << 8 | data[1])
                    if len(angles) > 200:
                        angles.pop(0)
                else:
                    read(i2c, address, b"\x00", 1)
            except OSError:
                errors[address] += 1
    for address, count in errors.items():
        report(count == 0, "%s: %d errors in %d reads at %d kHz" % (
            DEVICES[address], count, reads, frequency // 1000))
    if angles:
        print("AS5600: spread %d units over the last %d reads" % (
            max(angles) - min(angles), len(angles)))
    i2c.unlock()
    i2c.deinit()

# TMP36 on A2: a loose supply or ground reads ~0 V (-50 C) or wanders
tmp36 = analogio.AnalogIn(board.A2)
readings = []
for _ in range(200):
    millivolts = tmp36.value * tmp36.reference_voltage * 1000 / 65535
    readings.append((millivolts - 500) / 10)
    time.sleep(0.01)
mean = sum(readings) / len(readings)
text = "TMP36: mean %.1f C, min %.1f, max %.1f" % (mean, min(readings), max(readings))
if "tmp36" in ABSENT:
    print("skip", text, "(floating pin)")
else:
    report(0 < mean < 50 and max(readings) - min(readings) < 15, text)
tmp36.deinit()

battery = analogio.AnalogIn(board.VOLTAGE_MONITOR)
print("battery/VBAT pin: %.2f V" % (battery.value * battery.reference_voltage * 2 / 65535))
battery.deinit()
print("RESULT:", "%d failed" % len(failures) if failures else "all passed")
