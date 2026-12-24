# Hearthmate

An experimental robot that controls a wood stove air vent to achieve optimal combustion. Optimal combustion maximizes heat retention and minimizing creosote buildup.

## Hardware

- [Adafruit ESP32 Feather v2](https://learn.adafruit.com/adafruit-esp32-feather-v2/)
- [Adafruit Stepper + DC Motor FeatherWing](https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/)
- 2.3 Kg*cm NEMA16 Bipolar stepper
- [ams AS5600 position sensor](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor)
- MLX 90640 thermal 32x24 IR array
- TMP36 analog temperature sensor
- 5:1 gear ratio belt and pulley connecting motor to drive shaft
- mechanical linkage from drive shaft to vent control lever arm

## Software stack

- [CircuitPython 10.3.x](https://docs.circuitpython.org/en/stable/docs/index.html)
- [Adafruit Motorkit library](https://docs.circuitpython.org/projects/motorkit/en/latest/)
- [Adafruit motor library](https://docs.circuitpython.org/projects/motor/en/latest/)
- [Adafruit MiniMQTT library](https://docs.circuitpython.org/projects/minimqtt/en/latest/)
- Adafruit MLX90640 driver, forked in this repo (`firmware/adafruit_mlx90640.py`, overrides the library
  copy). `firmware/numpy_mlx90640.py` is a ulab version of its calculation, benchmarked and not used; see
  [docs_by_agents/MLX90640_PERFORMANCE.md](docs_by_agents/MLX90640_PERFORMANCE.md).
- Plus each library's respective dependencies (`firmware/requirements.txt`)

## Operating modes

- `timed_close`: closes the vent linearly over the Closing Duration.
- `temp_control`: closes the vent as fast as the fire allows while holding the camera's max
  temperature near a target (300°C), then closes gradually on coals. See
  [docs_by_agents/TEMPERATURE_TARGET_MODE.md](docs_by_agents/TEMPERATURE_TARGET_MODE.md).

Either mode starts when the vent is fully reopened after being closed (`AUTO_MODE` in
`settings.toml`, default `timed_close`) or from the Home Assistant mode select.

## Desktop setup

```bash
cp .env.example .env    # then set CIRCUP_WEBWORKFLOW_PASSWORD
uv sync                 # editor environment: Blinka + CircuitPython libraries, circup
```

- `firmware/`: the CircuitPython code. Its contents go in the device's root directory
  (CIRCUITPY), with `settings.toml` and the libraries in `lib/`.

- `scripts/deploy.sh`: install or update the firmware over the web workflow. `-n` only shows
  what differs, `--libs` also installs `firmware/requirements.txt`. After uploading it sends the reload
  command over MQTT (broker credentials in `~/.config/mosquitto_pub`) and reports whether the
  device resumed the burn; see below.
- `scripts/new_device.py`: set up a new board over USB, and check its wiring; see below.
- `scripts/tmux.sh`: watch the device log and state topics over MQTT (iTerm2: `tmux -CC`).
  Broker credentials go in `~/.config/mosquitto_sub`.
- `simulation/`: stove models fitted to recorded burns and closed-loop tests of `temp_control`
  (run with `uv run --project marimo`). `marimo/` has the burn data viewer.
- `service/`: the StoveLink service that records thermal frames and the device log to HDF5.
- `scripts/bench_mlx90640.py`: benchmark the camera calculation and the I2C bus on the device
  (`device`, `bus`), or check the drivers against each other on the desktop (`check`).

## Setting up a new device

For a replacement or spare ESP32 Feather V2. The board has no native USB, so it never shows up as a
CIRCUITPY drive: CircuitPython and `settings.toml` go over USB serial with
`scripts/new_device.py`, and everything after that over WiFi with `scripts/deploy.sh`.
`new_device.py` needs only `uv`. Every command interrupts the firmware, so don't use it on the board
in service.

1. **Antenna.** The w.FL version has no antenna of its own: connect one before anything else. Only
   steps 2 to 4 work over USB alone; the libraries and firmware go over WiFi. Once it is on WiFi,
   `info` shows the signal (−37 dBm on the bench with the antenna on).
2. **Plug in USB** and look at the board. macOS has the driver; the port is
   `/dev/cu.usbserial-*`, found by itself if it is the only one (otherwise `--port`).

   ```bash
   scripts/new_device.py info
   ```

   It prints the CircuitPython version, MAC, files, and the hostname
   (`cpy-ather_esp32_v2-<mac>`) that `deploy.sh` needs.
3. **CircuitPython**, if there is none or to change the version. This erases the board:

   ```bash
   scripts/new_device.py flash 10.3.2
   ```

4. **Settings.** Writes `settings.toml`: `firmware/settings.toml.example`, with the values from a
   file that has the credentials and calibration (a copy of another board's `settings.toml`; keep
   it out of the repo, e.g. in the ignored `reference/`):

   ```bash
   scripts/new_device.py settings --from reference/settings.toml --topic burnie-bench \
       --set HA_DISCOVERY_PREFIX=hearthmate-bench
   ```

   **Two running boards must not share `MQTT_TOPIC`**: it is also the MQTT client ID, so they
   would disconnect each other in turn, and both would obey the vent commands. The bench topic and
   discovery prefix keep the new board away from the stove and out of Home Assistant. The board
   restarts and joins WiFi; `info` then shows its address. On a board without the firmware, this
   also writes a starter `code.py` that turns WiFi power saving off: with CircuitPython's default
   the bare board stops answering within seconds, even with a strong signal, and `deploy.sh` hangs.
5. **Libraries and firmware**, over WiFi. Set both variables: otherwise they come from `.env`,
   which belongs to the board in service.

   ```bash
   export CP_HOST=cpy-ather_esp32_v2-<mac> HEARTHMATE_TOPIC=burnie-bench
   scripts/deploy.sh --libs --no-reload
   ```

   It takes about a minute, and the firmware starts when `code.py`, the last file, arrives. If it
   is interrupted, run it again: it uploads only what is missing.

   **Don't press reset or unplug the board right after an upload, or carelessly while the firmware
   runs.** A hard reset during a flash write leaves erased blocks (`0xFF`), also in files that
   weren't being written. After one, `scripts/deploy.sh -n` shows whether a firmware file changed.
6. **Wiring check.** Scans the I2C bus, then repeatedly reads the encoder, camera and motor
   FeatherWing at 100 and 400 kHz, and samples the TMP36. It never moves the motor:

   ```bash
   scripts/new_device.py check
   scripts/new_device.py check --absent camera encoder tmp36    # those aren't connected yet
   ```

   Any read error means a wiring or power problem. Run it with everything connected, for longer
   (`--seconds 300`) after changing the wiring, and while moving the cables.
7. **Firmware check.** `HEARTHMATE_TOPIC=burnie-bench scripts/tmux.sh`, or
   `scripts/new_device.py log` for the serial console, should reach "Starting main loop". Without
   an encoder the log says "using mock hardware": the vent is simulated, but a connected motor
   still turns. The `temp_control`, `reload` and `test_watchdog` commands on `burnie-bench/command`
   test the resume (see below).

**Putting it in service.** With the old board powered off, and the new one wired up and past
`check`:

1. Note the values set from Home Assistant, which a new board doesn't have: target, Closing
   Duration, overshoot, closed extra steps, step parameters. The new board's first start on the
   topic clears them:

   ```bash
   mosquitto_sub -h homeassistant -t burnie/controller/saved -C 1 -W 5
   ```

2. Change the topic in the board's own `settings.toml`, over WiFi. Don't use `new_device.py settings`
   here: it rewrites the whole file from `--from`, including a calibration done on this board since.

   ```bash
   # CIRCUP_WEBWORKFLOW_PASSWORD (in .env) is the board's CIRCUITPY_WEB_API_PASSWORD
   curl -fu ":$CIRCUP_WEBWORKFLOW_PASSWORD" http://$CP_HOST/fs/settings.toml \
       -o reference/settings-board.toml
   ```

   In that file set `MQTT_TOPIC = "burnie"`, comment out `HA_DISCOVERY_PREFIX`, and set the values
   from step 1 that have a setting (`VENT_OVERSHOOT`, `VENT_CLOSED_EXTRA_STEPS`, `TT_TARGET`,
   `STEP_*`): without one they return to the default after a power cut. Then upload it and reload:

   ```bash
   curl -fu ":$CIRCUP_WEBWORKFLOW_PASSWORD" -T reference/settings-board.toml \
       http://$CP_HOST/fs/settings.toml
   mosquitto_pub -h homeassistant -t burnie-bench/command -m reload
   ```

3. Set `CP_HOST` in `.env` to the new hostname.
4. Home Assistant shows the same "Burnie" device, with its entity names, history and dashboards, as
   long as `HA_DEVICE_ID` is the old board's (check with `grep HA_DEVICE_ID
   firmware/settings.toml.example`). It identifies the device and every entity; without it the
   firmware uses the hostname, which contains the MAC address, and Home Assistant creates a second
   device. The template has the ID the stove uses, so the board already has it. Don't run two boards
   with the same ID and discovery prefix.
5. With the stove cold, open the vent fully from Home Assistant, then close it, and watch it. In the
   other order, opening it after it was closed starts a burn (`AUTO_MODE`). If it doesn't reach the
   ends, compare the encoder angle there with `OPEN_POSITION` and `CLOSED_POSITION`: they hold only
   while the magnet and linkage stay as they were. The `test` command isn't for this: it turns the
   motor 60° back and forth without regard to the ends of the travel.

Done on 24 Dec 2026 with CircuitPython 11.0.1 on a w.FL board and a soldered perf-board: no I2C
errors at 100 or 400 kHz with everything connected, and a full open and close. The board it replaced
ran 10.3.2. Not tested: the `flash` command, and a burn on the new board.

## Restarts during a burn

A soft reboot (a deploy, the reload command or HA's Reload button, Ctrl-D in the REPL) resumes
the burn where it was: mode, controller phase and memory, burn timer (so the burn file doesn't
split), target, Closing Duration and step parameters. The device saves that state to the
retained topic `<MQTT_TOPIC>/controller/saved` on every phase change and vent move, and at least
every 30 s. At boot it resumes only if CircuitPython reports a reload rather than a hard start,
the device clock shows the state is under 5 minutes old (the clock restarts at 2000-01-01 after
a hard reset), and the vent is where it was saved. Otherwise, e.g. after a power cut, it starts
in idle as before. See `firmware/burn_state.py`; `simulation/restart.py` tests it.

A hardware watchdog resets the board if the main loop stops for `WATCHDOG_TIMEOUT` seconds
(120 by default): the board has frozen for good inside a network call while still answering
ping. The burn resumes after a watchdog reset too, if the device clock survived it; otherwise
it starts in idle. Tested on the board on 18 Oct 2026: reset 2 minutes after the main loop
stopped, a normal boot (not safe mode), the clock survived, and `temp_control` resumed after
142 s. To test it on a cold stove, send the `test_watchdog` command, which stops the
main loop:

```bash
mosquitto_pub -h homeassistant -t burnie/command -m test_watchdog
```

Autoreload is off while the firmware runs (`AUTORELOAD`), so a deploy reloads once with all
files in place. It is turned back on whenever the main loop exits, so a fixed upload still
reloads code that crashed.

`settings.toml` on the device holds WiFi, MQTT and web workflow credentials and isn't in the
repo. `scripts/new_device.py settings` creates it from `firmware/settings.toml.example`, which has every setting with the values
the stove runs; `scripts/deploy.sh` warns when the device's copy lacks one of its keys.
Firmware settings are read with `os.getenv` there, e.g. `AUTO_MODE`, `VENT_CLOSE_TIME`, the `TT_*` temperature control settings, `WIFI_POWER_MANAGEMENT` (`none` by default, `min`
is the CircuitPython default), `AUTORELOAD` (`off` by default), `WATCHDOG_TIMEOUT` and
`I2C_FREQUENCY` (100 kHz when unset; the board runs at 400000, the camera's limit for EEPROM
reads, which saves ~230 ms per thermal frame).

## TODO

- Main loop stalls of ~60 s, a few per day, since at least Dec 2025, blocking the whole board
  (seen inside mqtt_client.loop(), time.sleep() and the camera driver's arithmetic), and twice on
  18 Oct 2026 a permanent freeze (the board still answered ping). Cause: browsers connected to
  the web workflow. The stalls ended at the same second of the minute while Safari/Chrome tabs
  had its pages open; with them closed, the next stall and freeze came when Chrome connected to
  the board again and kept an idle connection open. Short requests (curl, wwshell, deploy.sh)
  haven't caused any. Don't open the web workflow in a browser; the watchdog recovers a freeze.
  Worth reporting to CircuitPython with a minimal reproduction.
- Corrupted thermal frames and I2C hangs: a race in the forked MLX90640 driver or the wiring.
  Bad frames are kept out of control; the STEMMA QT power-cycle recovery is untested on hardware
  (its driver re-init failed on a sensor with deviating pixels until 19 Oct 2026). The bus runs
  at 400 kHz since 19 Oct 2026: watch whether these change.
- TMP36 drifts down and then reads −35.8°C (the ADC floor, ~0 V) for minutes at a time
  (17 Oct 2026, 13:30–17:40): likely a loose supply or ground connection.
- A hard reset or power cut during a flash write can damage files that weren't being written: on
  24 Dec 2026 a reset over USB, most likely while the firmware wrote its log in `/logs`, erased the
  end of `code.py` and the `/logs` directory on the new board (CircuitPython 11.0.1). It boots into a
  syntax error after that. The board in service writes the same log: consider a file log level of
  `ERROR`, or no file log, and run `scripts/deploy.sh -n` after a power cut.
- Explicit indication in HA and LED when mock hardware is selected due to the I2C scan result
- Detect a stalled or slipping motor and report it in HA: per-move position error is already
  published, but nothing acts on it, and nothing tracks slippage over a full open→closed travel
  ((steps_needed - actual_steps) / steps_needed). End stops make a plain exception unsafe.
- `temp_control` closes quickly early in the burn; check against more burns.
- Type-check the firmware (e.g. pyright in the root uv environment)
