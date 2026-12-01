# PORT_PLAN — Freenove Big Hexapod: Raspberry Pi → Orange Pi 4 Pro (Allwinner A733, Debian)

Reference source: `freenove-src/Code/Server` (upstream pinned `b7d228c`).
Ported tree: `server/` (in place) + new `hal/` package + `tests/` + `deploy/`.

Everything below is split into **what changed**, the **board→pin/bus mapping
tables**, and the **TODO(verify-on-hardware)** list. Items that could not be
confirmed off-board are marked `TODO(verify-on-hardware)` rather than guessed.

## 1. What changed

### 1.1 `hal/` (new package)
Implements the frozen contract from `BRIEF.md`:

| module | contents |
|---|---|
| `hal/__init__.py` | `get_board()`, `get_i2c_bus(n)`, `make_gpio_out(pin)`, `make_gpio_in(pin, pull=None)`, `make_distance_sensor(trig, echo, max_distance)`, `make_camera(...)` |
| `hal/board.py` | `BoardInfo(kind, model, soc, is_opi, is_pi)` from `/proc/device-tree/model` + `/proc/cpuinfo`; `kind ∈ {opi, pi, unknown}` |
| `hal/i2c.py` | `open_bus(n=1)` autodetect (`/dev/i2c-*`, try 1,0,2,…); smbus2 → smbus; override via `ROBOT_I2C_BUS` / params `I2c_Bus` |
| `hal/gpio.py` | libgpiod `OutPin`/`InPin`, `HC_SR04DistanceSensor` (metres, EMA-smoothed) |
| `hal/camera.py` | V4L2/`cv2` `CameraBackend` yielding JPEG frames (`start_stream`/`get_frame`/`stop_stream`/`save_image`/`close`) |

`ROBOT_SIM=1` makes every backend a logging stub with the same interface, so the
whole stack imports and `tests/smoke_test.py` runs with no hardware.

### 1.2 Application layer (this worker — child B)

| file | change |
|---|---|
| `server/control.py` | `gpiozero.OutputDevice(4)` → `hal.make_gpio_out(GpioMap.servo_power_gate)`. **`on()` still disables servo power** (stock semantics kept, and asserted in the smoke test). Added `load_gpio_map()` reading params `GpioMap` over OPi defaults. `read_from_txt`/`save_to_txt` now resolve `point.txt` next to the module (cwd-independent, with a safe fallback to `[[140,0,0]]×6` if missing) instead of crashing when the systemd unit starts elsewhere. Path bootstrap so `hal` is importable from a checkout **and** from `/opt/hexapod`. |
| `server/server.py` | `get_interface_ip()` no longer hardcodes `wlan0`: it resolves `ROBOT_IFACE` → default-route interface (`/proc/net/route`) → known names (`wlan0/eth0/end0/…`) → first non-`lo` interface → `0.0.0.0` fallback. Added `_interface_ip(name)` + `detect_primary_interface()` helpers and a pure `parse_command_frame()` used by the receive loop. **TCP framing and all command strings unchanged** (byte-identical wire protocol). |
| `server/main.py` | Rewritten entry point. **Headless by default** (starts video :8002 + command :5002 directly, like stock `-n -t`). `--ui` (or nothing) keeps the PyQt5 window *if PyQt5 is installed*, else prints a message and falls back to headless — never crashes on a display-less board. Old `-t`/`-n` flags still accepted; `-h/--help` added. |
| `server/parameter.py` | `get_raspberry_pi_version()` now delegates to `hal.get_board()` (returns 2 only on a real Pi 5, else 1 → selects the SPI WS2812 path on the OPi). params file resolved cwd-independently (`ROBOT_PARAMS` supported). Adds `I2c_Bus`, `GpioMap`, `Camera` keys on create; `merge_defaults()` merges missing keys into a pre-port `params.json` **without clobbering**. `deal_with_param()` only asks for `Pcb_Version` and auto-skips prompts when stdin is not a TTY (unattended boot). |
| `server/led.py` | `rpi_ledpixel` (Pi-only `rpi_ws281x`) import guarded — its absence no longer breaks `from led import Led`. `is_support_led_function` is initialised before any branch and a failed SPI backend just disables LEDs. |
| `server/requirements.txt` | new/updated pip list (see §4). |

Unchanged on purpose (per brief): `command.py`, `pid.py`, `kalman.py`,
`Thread.py`, `servo.py`, `adc.py`, `buzzer.py`, `ultrasonic.py`, `imu.py`,
`camera.py`, `spi_ledpixel.py`, `tcp_server.py`, `test.py` — the remaining
hardware coupling lives in those modules and is routed through `hal` by the
other worker. `ui_server.py` is untouched (PyQt5-only, now optional).

## 2. Board → bus / pin mapping

### 2.1 I2C buses
| device | addr | stock (RPi) | OPi 4 Pro target | notes |
|---|---|---|---|---|
| PCA9685 servo driver #1 | `0x40` | `/dev/i2c-1` | `hal.i2c` selected bus (usually `1`) | 50 Hz, 12-bit; channel→board logic unchanged in `servo.py` |
| PCA9685 servo driver #2 | `0x41` | `/dev/i2c-1` | same bus | |
| ADS7830 ADC (battery) | `0x48` | `/dev/i2c-1` | same bus | channels 0 & 4 |
| MPU-6050 IMU | `0x68` | `/dev/i2c-1` | same bus | `mpu6050` lib, bus kwarg routed via params `I2c_Bus` |

Bus number is resolved in order: `ROBOT_I2C_BUS` env → `params.json:I2c_Bus` →
autodetect (`/dev/i2c-*`, tried 1, 0, 2, …).

### 2.2 GPIO lines (`GpioMap`)
The stock code uses Raspberry Pi **BCM** numbers in code and a physical pin on
the PCB. On the OPi 4 Pro the equivalent is a **libgpiod line offset** on the
mainline PIO controller (`gpiochip0`/`/dev/gpiochip*`). The table gives the
defaults shipped in `server/parameter.py::opi_gpio_map()` and
`templates/params.json`; they are placeholders until confirmed on the board.

| signal | BCM (stock) | `GpioMap` key | OPi default | header pin (TBD) | status |
|---|---|---|---|---|---|
| Servo power gate | 4 | `servo_power_gate` | 4 | TBD | `TODO(verify-on-hardware)` |
| Buzzer | 17 | `buzzer` | 7 | TBD | `TODO(verify-on-hardware)` |
| HC-SR04 TRIG | 27 | `sonic_trig` | 27 | TBD | `TODO(verify-on-hardware)` |
| HC-SR04 ECHO | 22 | `sonic_echo` | 22 | TBD | `TODO(verify-on-hardware)` |
| WS2812 data (bitbang fallback) | 10 | `led_data` | 10 | TBD | `TODO(verify-on-hardware)` |

Override any of these in `server/params.json` → `GpioMap` without touching code.

### 2.3 SPI / LED
| function | stock | OPi target | notes |
|---|---|---|---|
| WS2812 strip | `spidev0.0` MOSI, GRB, 8 px | `spidev<bus>.<cs>` MOSI | `PCB_Version 2` → `spi_ledpixel.py` (spidev). PCB v1 + non-Pi → LED disabled gracefully. SPI bus/device are the `Freenove_SPI_LedPixel(count, bright, 'GRB', bus, device)` args. `TODO(verify-on-hardware)`: which `spidev*` the A733 exposes and its max clock (WS2812 needs ~6.4 MHz on bus 0 / 8 MHz otherwise). |

### 2.4 Camera / network
| function | stock | OPi target |
|---|---|---|
| Video capture | `picamera2` (CSI) | `hal.camera` V4L2 (`cv2.VideoCapture`) on `/dev/video0`; `v4l2-ctl`/`ffmpeg` JPEG fallback |
| Video stream port | `8002` TCP, JPEG length-prefixed `<I` | unchanged |
| Command port | `5002` TCP, `\n`-framed `#`-separated ASCII | unchanged |
| Bind address | hardcoded `wlan0` | autodetected primary interface |

## 3. TODO(verify-on-hardware)

1. `TODO(verify-on-hardware)` — **Exact libgpiod line numbers** for servo gate,
   buzzer, sonic trig/echo, LED data. Run `gpiodetect && gpioinfo gpiochip0` and
   check the OPi 4 Pro 40-pin header silkscreen vs `/proc/device-tree/model`.
   Fix by editing `params.json:GpioMap` (preferred) or `opi_gpio_map()`.
2. `TODO(verify-on-hardware)` — **Active-high polarity** of the servo power gate.
   Port keeps stock semantics (`on()` = power **off**); confirm with a meter.
3. `TODO(verify-on-hardware)` — **HC-SR04 echo level**. Stock RPi expects 3.3 V
   echo; A733 GPIO may be 3.3 V tolerant only — confirm a divider is fitted /
   level is safe before connecting ECHO.
4. `TODO(verify-on-hardware)` — **HC-SR04 timing** (`hal.gpio.HC_SR04DistanceSensor`):
   confirm real distances track a tape measure and the EMA settles.
5. `TODO(verify-on-hardware)` — **I2C bus number** (`i2cdetect -l`); the default
   `1` is a guess for Armbian. Also confirm all four devices appear and at which
   addresses (`0x40/0x41/0x48/0x68`).
6. `TODO(verify-on-hardware)` — **WS2812 SPI bus/device + clock**; verify colours
   are correct (GRB order) and that the strip is not garbled.
7. `TODO(verify-on-hardware)` — **Camera**: which `/dev/video*` is the CSI/USB
   camera, and whether the kernel exposes MJPEG (avoids re-encoding). Confirm
   the stock client can decode the 400×300 JPEG stream on :8002.
8. `TODO(verify-on-hardware)` — **Overlay names** for I2C/SPI on the OPi 4 Pro
   Debian boot env (`i2c1 i2c0 spi-spidev` assumed in `deploy/install.sh`).
9. `TODO(verify-on-hardware)` — **Servo PWM** timing at 50 Hz across both
   PCA9685 boards (calibration/inverting in `servo.py` unchanged, but the
   physical servos may need the stock calibration re-run via `CMD_CALIBRATION`).
10. `TODO(verify-on-hardware)` — **mpu6050 bus kwarg**: DONE in code - `imu.py`
    now takes the bus from `hal.get_bus_number()` (`ROBOT_I2C_BUS` /
    `params.json:I2c_Bus` / autodetect) and its error path runs
    `i2cdetect -y <that bus>`. On the board, confirm `0x68` responds on the
    resolved bus.

11. RESOLVED — **In-place port state**: `server/buzzer.py`, `server/ultrasonic.py`,
    `server/camera.py`, `server/pca9685.py`, `server/adc.py` and `server/imu.py`
    were ported through `hal/` (no `gpiozero`/`picamera2`/`libcamera`/raw
    `smbus.SMBus(1)` left in code). The full-tree grep below is clean.

12. RESOLVED — **Smoke test against the real `hal/`**:
    `ROBOT_SIM=1 python3 tests/smoke_test.py` now passes **10/10** against the
    actual package (no shim), from a foreign cwd. `imu.py` was the last blocker
    (it hard-imported the `mpu6050` pip package); it now falls back to a
    simulated MPU6050 whenever the package is missing or `ROBOT_SIM=1`.

## 4. requirements.txt

Newly added (pip side; `deploy/install.sh` prefers apt for the first four):
`numpy`, `smbus2`, `spidev`, `gpiod`, `mpu6050-raspberrypi`, `opencv-python-headless`.
Append-only — nothing that already existed was removed. If the HAL worker adds
its own entries, merge (do not overwrite).

## 5. Verification

```
python3 -m py_compile hal/*.py server/*.py        # zero errors                OK
ROBOT_SIM=1 python3 tests/smoke_test.py           # 10/10, exit 0              OK
grep -rn "gpiozero\|RPi.GPIO\|pigpio\|picamera2\|libcamera" server/ hal/   # no matches  OK
```

All three pass with the real `hal/` package present (no shim). The smoke test
imports 15 server modules + 4 hal modules, exercises the hal stub surface,
the angle round-trip (max err 2.0, home `(0,140,0)` exact), 14-command parse
round-trip, servo-gate semantics, both gait loops, interface autodetect and the
optional LED path.