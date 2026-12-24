#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5", "esptool>=5"]
# ///
"""
Set up a new Adafruit ESP32 Feather V2 over USB serial. The board has no CIRCUITPY drive, so
CircuitPython is written with esptool and settings.toml through the serial REPL; once that has the
board on WiFi, scripts/deploy.sh installs the libraries and the firmware. See README.md, "Setting up
a new device".

    scripts/new_device.py info                 version, MAC, web workflow hostname, files
    scripts/new_device.py flash 10.3.2         ERASE the board and install CircuitPython
    scripts/new_device.py settings --from FILE --topic TOPIC
                                               write settings.toml: firmware/settings.toml.example
                                               with the values of FILE filled in
    scripts/new_device.py check                test the wiring (never moves the motor);
                                               --absent PART... for what isn't connected yet
    scripts/new_device.py exec FILE            run a local Python file on the board
    scripts/new_device.py log                  restart the board and show its output

The port is found by itself when one USB serial adapter is connected; otherwise use --port. Every
command interrupts the firmware and restarts it afterwards: not for a board in service.
"""

import argparse
import base64
import re
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import serial
from serial.tools import list_ports

REPO = Path(__file__).resolve().parent.parent
TEMPLATE = REPO / "firmware" / "settings.toml.example"
BOARD = "adafruit_feather_esp32_v2"
DOWNLOAD = (
    "https://adafruit-circuit-python.s3.amazonaws.com/bin/{board}/en_US/"
    "adafruit-circuitpython-{board}-en_US-{version}.bin"
)
SETTING = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.*?)\s*$")

# code.py until the firmware is there. With CircuitPython's default WiFi power saving (MIN) a bare
# board stopped answering within seconds and deploy.sh hung (24 Dec 2026, 11.0.1). With the antenna
# on and -37 dBm, 4 of 14 requests were answered, against 52 of 52 without power saving. The
# firmware turns it off too (WIFI_POWER_MANAGEMENT).
STARTER = b"""import wifi
wifi.radio.power_management = wifi.PowerManagement.NONE
print("Ready for scripts/deploy.sh at", wifi.radio.hostname, wifi.radio.ipv4_address)
"""

INFO = """
import os, sys, wifi, microcontroller, storage
version = ".".join(str(n) for n in sys.implementation.version[:3])
print("CircuitPython", version, "on", os.uname().machine)
print("MAC", ":".join("%02x" % b for b in wifi.radio.mac_address))
print("hostname", wifi.radio.hostname, "(CP_HOST for scripts/deploy.sh)")
access_point = wifi.radio.ap_info
print("WiFi", wifi.radio.ipv4_address or "not connected",
      "signal %d dBm" % access_point.rssi if access_point else "")
print("reset reason", microcontroller.cpu.reset_reason)
stat = os.statvfs("/")
print("disk %d of %d KB free" % (stat[0] * stat[3] // 1024, stat[0] * stat[2] // 1024))
def walk(path):
    for name in sorted(os.listdir(path)):
        full = path + name
        info = os.stat(full)
        if info[0] & 0x4000:
            print("  " + full + "/")
            walk(full + "/")
        else:
            print("  %s (%d bytes)" % (full, info[6]))
walk("/")
"""


class Repl:
    """The board's raw REPL, over the USB serial adapter"""

    def __init__(self, port):
        self.serial = serial.Serial()
        self.serial.port = port
        self.serial.baudrate = 115200
        self.serial.timeout = 0.1
        # DTR and RTS drive the boot and reset pins, and RTS alone resets the board. Opening the
        # port asserts both, so release RTS first. A hard reset while CircuitPython writes to flash
        # (e.g. the firmware's log file) leaves erased blocks in unrelated files: it cut off the
        # end of code.py on 24 Dec 2026.
        self.serial.dtr = True
        self.serial.rts = True
        self.serial.open()
        self.serial.rts = False
        self.serial.dtr = False

    def reset(self):
        "Restart the board from its raw REPL, as after power on, with the filesystem flushed"
        self.run(
            "import os, time, microcontroller\nos.sync()\ntime.sleep(2)\nmicrocontroller.reset()",
            wait=False,
        )

    def read_until(self, ending, timeout, echo=False):
        """
        Read until the output ends with ending.

        Args:
            ending: bytes to wait for
            timeout: seconds without that ending before giving up
            echo: print the output (without ending) as it arrives
        """
        data = b""
        deadline = time.monotonic() + timeout
        while not data.endswith(ending):
            byte = self.serial.read(1)
            if byte:
                data += byte
                if echo and byte != ending:
                    sys.stdout.buffer.write(byte)
                    sys.stdout.flush()
            elif time.monotonic() > deadline:
                raise TimeoutError(f"no answer from the board; last output: {data[-200:]!r}")
        return data

    def enter(self):
        "Interrupt whatever runs and enter the raw REPL"
        for _ in range(15):
            self.serial.write(b"\r\x03\x03")
            time.sleep(0.3)
            self.serial.reset_input_buffer()
            self.serial.write(b"\r\x01")
            try:
                self.read_until(b"raw REPL; CTRL-B to exit\r\n>", 1)
                return
            except TimeoutError:
                continue  # still booting
        sys.exit("The board doesn't reach the REPL. Is CircuitPython installed (flash)?")

    def run(self, code, timeout=30, echo=False, wait=True):
        """
        Run code on the board and return its output; exits if it raises. Uses raw paste mode, whose
        flow control keeps the UART from dropping characters. Without wait, returns once it is sent.
        """
        data = code.encode()
        self.serial.write(b"\x05A\x01")
        answer = self.read_until(b"\x01", 2)
        if not answer.endswith(b"R\x01"):
            sys.exit(f"The board's REPL has no raw paste mode: {answer!r}")
        window = int.from_bytes(self.serial.read(2), "little")
        credit = window
        while data:
            while credit == 0 or self.serial.in_waiting:
                byte = self.serial.read(1)
                if byte == b"\x01":
                    credit += window
                elif byte == b"\x04":
                    sys.exit("The board refused the code")
            chunk, data = data[:credit], data[credit:]
            self.serial.write(chunk)
            credit -= len(chunk)
        self.serial.write(b"\x04")
        self.read_until(b"\x04", 5)  # end of the paste, after any leftover window bytes
        if not wait:
            return ""
        output = self.read_until(b"\x04", timeout, echo)[:-1]
        error = self.read_until(b"\x04", 5)[:-1]
        self.read_until(b">", 5)
        if error:
            sys.exit("Error on the board:\n" + error.decode("utf8", "replace"))
        return output.decode("utf8", "replace")

    def write_file(self, path, content):
        "Write bytes to a file on the board and check them by reading them back"
        self.run(f"import binascii\nf = open({path!r}, 'wb')")
        for start in range(0, len(content), 384):
            chunk = base64.b64encode(content[start : start + 384]).decode()
            self.run(f"f.write(binascii.a2b_base64({chunk!r}))")
        self.run("f.close()")
        stored = self.run(f"print(binascii.b2a_base64(open({path!r}, 'rb').read()).decode())")
        if base64.b64decode(stored) != content:
            sys.exit(f"{path} on the board differs from what was sent")

    def close(self):
        "Leave the raw REPL and restart code.py"
        self.serial.write(b"\x02")
        time.sleep(0.2)
        self.serial.write(b"\x04")
        self.serial.flush()
        time.sleep(0.2)
        self.serial.close()


def find_port():
    "The only connected USB serial adapter"
    ports = [port.device for port in list_ports.comports() if port.vid]
    if len(ports) != 1:
        sys.exit(f"Choose one with --port: {', '.join(ports) or 'no USB serial adapter found'}")
    return ports[0]


def read_settings(path):
    "Uncommented settings of a settings.toml, as {key: value as written}"
    matches = map(SETTING.match, path.read_text().splitlines())
    return {match[1]: match[2] for match in matches if match}


def esptool(port, *arguments):
    subprocess.run(
        [sys.executable, "-m", "esptool", "--chip", "esp32", "--port", port, *arguments], check=True
    )


def flash(port, version, image, assume_yes):
    "Erase the board and write CircuitPython: a release to download, or a local .bin"
    if image is None:
        url = DOWNLOAD.format(board=BOARD, version=version)
        image = REPO / "build" / url.rsplit("/", 1)[1]
        if not image.exists():
            print("Downloading", url)
            image.parent.mkdir(exist_ok=True)
            with urllib.request.urlopen(url) as response:
                image.write_bytes(response.read())
    print(f"{image} ({image.stat().st_size} bytes)")
    if not assume_yes:
        answer = input(f"ERASE everything on the board at {port} and install it? [y/N] ")
        if answer.lower() != "y":
            sys.exit(1)
    esptool(port, "erase-flash")
    esptool(port, "--baud", "921600", "write-flash", "0x0", str(image))


def write_settings(port, source, topic, overrides, force):
    """
    Write settings.toml: the template with the values of source, the topic and the overrides.
    Starting from the template keeps settings that an old copy lacks.
    """
    values = read_settings(source)
    values["MQTT_TOPIC"] = f'"{topic}"'
    for override in overrides:
        key, _, value = override.partition("=")
        values[key] = value if re.fullmatch(r"-?\d+", value) else f'"{value}"'
    lines = []
    for line in TEMPLATE.read_text().splitlines():
        match = SETTING.match(line)
        if match and match[1] in values:
            line = f"{match[1]} = {values.pop(match[1])}"
        lines.append(line)
    if values:
        lines += ["", "# Not in firmware/settings.toml.example"]
        lines += [f"{key} = {value}" for key, value in values.items()]
    empty = [m[1] for m in map(SETTING.match, lines) if m and m[2] in ('"..."', '""')]
    if empty:
        sys.exit(f"No value for {', '.join(empty)} in {source}")

    repl = Repl(port)
    repl.enter()
    # A fresh CircuitPython has an empty one
    exists = repl.run(
        "import os\nprint('settings.toml' in os.listdir('/') and os.stat('/settings.toml')[6] > 0)"
    ).strip() == "True"
    if exists and not force:
        repl.close()
        sys.exit("The board already has a settings.toml; --force replaces it")
    repl.write_file("/settings.toml", "\n".join(lines).encode() + b"\n")
    if repl.run("print('hardware.py' in os.listdir('/'))").strip() == "False":
        repl.write_file("/code.py", STARTER)
    # WiFi and the web workflow start at a full restart only
    repl.reset()
    time.sleep(3)
    repl.serial.close()
    print(f"settings.toml written, MQTT_TOPIC {topic}; the board restarts and joins WiFi")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--port", help="serial port, e.g. /dev/cu.usbserial-...")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("info")
    command = commands.add_parser("flash")
    command.add_argument("version", nargs="?", help="CircuitPython release, e.g. 10.3.2")
    command.add_argument("--image", type=Path, help="a local .bin instead of a download")
    command.add_argument("-y", "--yes", action="store_true", help="erase without asking")
    command = commands.add_parser("settings")
    command.add_argument("--from", dest="source", type=Path, required=True)
    command.add_argument("--topic", required=True, help="MQTT_TOPIC, unique per running board")
    command.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    command.add_argument("--force", action="store_true", help="replace an existing settings.toml")
    command = commands.add_parser("check")
    command.add_argument("--seconds", type=int, default=30, help="duration of the repeated reads")
    command.add_argument(
        "--absent", nargs="+", default=[], choices=("camera", "encoder", "motor", "tmp36"),
        help="parts that aren't connected yet, so not a failure",
    )
    command = commands.add_parser("exec")
    command.add_argument("file", type=Path)
    command = commands.add_parser("log")
    command.add_argument("--seconds", type=float, help="stop after this long (default: Ctrl-C)")
    options = parser.parse_args()
    port = options.port or find_port()

    if options.command == "flash":
        if not (options.version or options.image):
            parser.error("flash needs a version or --image")
        flash(port, options.version, options.image, options.yes)
    elif options.command == "settings":
        write_settings(port, options.source, options.topic, options.set, options.force)
    elif options.command == "log":
        repl = Repl(port)
        repl.enter()
        repl.reset()
        end = time.monotonic() + options.seconds if options.seconds else float("inf")
        try:
            while time.monotonic() < end:
                sys.stdout.buffer.write(repl.serial.read(256))
                sys.stdout.flush()
        except KeyboardInterrupt:
            pass
    else:
        if options.command == "info":
            code, timeout = INFO, 30
        elif options.command == "check":
            code = f"SOAK = {options.seconds}\nABSENT = {tuple(options.absent)!r}\n"
            code += (REPO / "scripts/device_check.py").read_text()
            timeout = 30 + options.seconds
        else:
            code, timeout = options.file.read_text(), 600
        repl = Repl(port)
        repl.enter()
        try:
            output = repl.run(code, timeout, echo=True)
        finally:
            repl.close()  # never leave a board sitting in the REPL instead of its firmware
        if options.command == "check" and "RESULT: all passed" not in output:
            sys.exit(1)


if __name__ == "__main__":
    main()
