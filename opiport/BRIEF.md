# opiport BRIEF — port Freenove Big Hexapod server from Raspberry Pi to Orange Pi 4 Pro (Debian)

## Objective
Produce a working, import-clean Python port of the Freenove Big Hexapod `Code/Server`
tree so it runs on an **Orange Pi 4 Pro (Allwinner A733, Debian/Armbian)** instead of a
Raspberry Pi. Same robot behaviour, same TCP command/video protocol to the stock client.

## Source (read-only reference)
- Stock RPi source: `server/` (copy of upstream `Code/Server`, pinned commit b7d228c)
- Upstream clone kept at: `freenove-src/`
- Output goes **in place** in `server/` (ported modules), plus new `hal/` package and docs.

## Deliverables
1. `hal/` package — hardware abstraction (see API contract below).
2. Ported `server/*.py`: `servo.py, adc.py, buzzer.py, ultrasonic.py, imu.py, led.py,
   camera.py, parameter.py, control.py, server.py, main.py`.
3. `PORT_PLAN.md` — what changed, board→pin/bus mapping tables, open items.
4. `BRINGUP.md` — step-by-step first-boot bring-up checklist for the OPi 4 Pro.
5. `deploy/install.sh` — apt/pip deps + systemd unit + i2c/spi enable, idempotent.
6. `requirements.txt`, `templates/params.json`.
7. `tests/smoke_test.py` — imports every module with `ROBOT_SIM=1` and exercises
   angle math + command parsing with no hardware present. MUST pass here.

## Hard rules
- **No `gpiozero`, no `RPi.GPIO`, no `pigpio`, no `picamera2`, no `libcamera`.** All broken
  out behind `hal/`.
- **Debian target.** Do not add Arch-specific paths. Vendor sun60iw2 kernel assumed.
- Keep the wire protocol byte-identical (`server.py` framing, command strings in `command.py`).
- Pure-Python files need no change and must NOT be rewritten: `command.py`, `pid.py`,
  `kalman.py`, `Thread.py`. Leave them alone.
- `main.py`: drop the hard PyQt5 GUI requirement — default to headless (`-n` behaviour),
  optional `--ui` keeps PyQt if present. Must not crash on a board with no display.

## HAL API contract (implement exactly)
```
hal/__init__.py        -> get_board(), get_i2c_bus(n), make_gpio_out(pin),
                          make_gpio_in(pin, pull=None), make_distance_sensor(trig, echo, max_distance),
                          make_camera(...)
hal/board.py           -> BoardInfo(kind, model, soc, is_opi, is_pi); detect from
                          /proc/device-tree/model + /proc/cpuinfo. kind in {"opi","pi","unknown"}.
hal/i2c.py             -> open_bus(n=1) autodetects available bus (try 1,0,2,...) using
                          /dev/i2c-*; prefer smbus2, fall back to smbus; bus number overridable
                          via env ROBOT_I2C_BUS and params.json key I2c_Bus.
hal/gpio.py            -> GPIOD-backed OutPin(value=0, active_high=True) with
                          .on()/.off()/.value/.close(); InPin(pin, pull); and
                          HC_SR04DistanceSensor(trigger, echo, max_distance) implementing
                          .distance (metres, EMA-smoothed) and .close(). Use libgpiod
                          (`gpiod`). Chip/line map comes from params.json
                          `GpioMap` {buzzer, servo_power_gate, sonic_trig, sonic_echo, led_data}
                          with OPi defaults documented in PORT_PLAN.md.
hal/camera.py          -> V4L2/cv2 camera: CameraBackend that yields JPEG frames.
                          Prefer `cv2.VideoCapture` (V4L2); if unavailable, spool to a
                          JPEG encoder via `v4l2-ctl`/`ffmpeg` fallback. Interface mirrors
                          the stock Camera: start_stream(), get_frame()->bytes, stop_stream(),
                          save_image(path), close().
```
`ROBOT_SIM=1` must make every backend a no-op stub that still satisfies the interface and
logs what it would do, so the whole stack imports and the smoke test runs on a laptop.

## Mapping notes (from recon — verify against source)
- Servos: 2× PCA9685 on I2C (`0x40`,`0x41`), 50Hz. Only the bus handle changes
  (smbus→smbus2 via hal.i2c). Keep `servo.py` channel→board logic as-is.
- ADC ADS7830 `0x48`, MPU6050 `0x68` — same I2C change. `imu.py` uses the `mpu6050` pypi lib
  (bus kwarg) — route the bus number through hal/params. `imu.py` calls `i2cdetect -y 1`
  on error — make the bus dynamic.
- Buzzer BCM17 → `GpioMap.buzzer`; servo power gate BCM4 → `GpioMap.servo_power_gate`
  (note: `on()` **disables** servo power, keep that semantics).
- HC-SR04 trig27/echo22 → `GpioMap.sonic_trig/echo`; rewrite pin timing natively (no gpiozero).
- LED: WS2812. PCBv1 = `rpi_ledpixel` (rpi_ws281x, Pi-only) → on OPi use SPI path
  (`spi_ledpixel.py`, spidev) or `GpioMap.led_data` bitbang; default the OPi to SPI MOSI.
  Guard: if neither backend loads, `is_support_led_function=False` (must not crash server).
- Camera `picamera2` → `hal.camera` V4L2 backend, still JPEG over TCP :8002.
- `parameter.py`: replace `get_raspberry_pi_version()` with board detection via hal.board;
  keep `params.json` keys, add `I2c_Bus`, `GpioMap`, `Camera`. `Pcb_Version` still asked once.
- `server.py`: `get_interface_ip()` hardcodes `wlan0` — autodetect the primary non-lo
  interface (wlan0/eth0/end0) and bind there.
- `control.py`: only `gpiozero.OutputDevice` for the servo gate → hal GPIO.

## Verification (required before you report done)
- `python3 -m py_compile` on every ported file: zero errors.
- `ROBOT_SIM=1 python3 tests/smoke_test.py` passes.
- `grep -rn "gpiozero\|RPi.GPIO\|pigpio\|picamera2\|libcamera" server/ hal/` returns nothing.
- List every file created/changed in your final message.

## Output
Write everything under `/root/.openclaw/workspace/hexapod/opiport/`. Report the file list,
the verification command output, and any open item you could not resolve (be specific —
do not guess silently, mark it `TODO(verify-on-hardware)` in PORT_PLAN.md).