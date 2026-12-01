# BRINGUP — first boot on Orange Pi 4 Pro (Allwinner A733, Debian/Armbian)

Follow top to bottom. Each step has the exact command and the expected result.
Do the hardware steps **before** starting the server so a mis-wired gate or bus
can't be blamed on software.

## 0. Assumptions

- OPi 4 Pro flashed with a Debian/Armbian image, network up, `sudo` available.
- You have the robot powered from its own battery (the Pi is separate).
- `deploy/install.sh` has been run once, or you'll run it in step 3.

## 1. Base system checks

```bash
uname -a
cat /proc/device-tree/model          # expect something with "Orange Pi 4" / sun60iw2
python3 --version                    # expect 3.11+
```
Record the exact model string — it feeds `hal.board`.

## 2. Enable and verify I2C + SPI (needs a reboot)

```bash
# install.sh edits /boot/armbianEnv.txt with: overlays=i2c1 i2c0 spi-spidev
grep -E '^overlays=' /boot/armbianEnv.txt || echo "MISSING - see deploy/install.sh"
sudo reboot
```

After reboot:
```bash
i2cdetect -l                        # expect at least one i2c bus (usually i2c-1)
ls -l /dev/i2c-* /dev/spidev*       # both should exist
gpiodetect                          # expect >=1 gpiochip
```
> `TODO(verify-on-hardware)`: if `i2c-1` is absent, note the real bus number and
> set `I2c_Bus` in `server/params.json` or export `ROBOT_I2C_BUS=<n>`.

## 3. Install the software

```bash
cd /path/to/opiport
sudo bash deploy/install.sh                 # apt+pip, overlays, systemd unit
# (re-run safe; use --no-deps / --no-unit to skip parts)
```

## 4. Verify the robot hardware buses

```bash
sudo i2cdetect -y 1
```
Expect **four** devices: `0x40`, `0x41` (PCA9685 servos), `0x48` (ADS7830 ADC),
`0x68` (MPU-6050). Missing device ⇒ check wiring/pullups before continuing.

HC-SR04 and WS2812 are not on I2C; check the GPIO/SPI section instead:
```bash
gpioinfo gpiochip0 | head -40       # find the free lines for the GpioMap signals
ls /dev/spidev*                     # confirm the SPI bus the strip is wired to
```
> `TODO(verify-on-hardware)`: reconcile the `GpioMap` line numbers in
> `server/params.json` with what `gpioinfo` shows. See PORT_PLAN.md §3.1.

## 5. Software self-test with no hardware (laptop / board)

```bash
cd /path/to/opiport
ROBOT_SIM=1 python3 tests/smoke_test.py     # expect "SMOKE TEST OK" and exit 0
```
This proves imports, angle math, protocol parsing and gait math run without any
device access.

## 6. First real run (foreground, watch the logs)

```bash
cd /opt/hexapod/server
sudo python3 main.py                        # headless: command :5002, video :8002
```
Expected output:
```
Server address: <ip> (interface <name>, video :8002, command :5002)
Hexapod server running headless. Ctrl-C to stop.
```
- The interface/IP is autodetected; if it picks the wrong one, set
  `ROBOT_IFACE=wlan0` (or `eth0`) in the systemd unit's `Environment=`.
- If `params.json` is missing, the first run writes defaults (PCB Version only;
  non-interactive stdin keeps existing values).

### First hardware motions (in order, one at a time)
1. **Servo power gate** — from the stock client send `CMD_SERVOPOWER#1`
   (power ON). Listen for the servo rail coming alive. `CMD_SERVOPOWER#0`
   disables it. (Remember: `on()` = power **off**.)
2. **Buzzer** — `CMD_BUZZER#1` / `#0`.
3. **Ultrasonic** — `CMD_SONIC`, verify the returned cm tracks a tape measure.
4. **Camera** — check the client shows a 400×300 JPEG stream on :8002.
5. **LED** — `CMD_LED_MOD#1` then `CMD_LED#<r>#<g>#<b>`; verify colours (GRB).
6. **Servos / legs** — re-run the stock calibration (`CMD_CALIBRATION…`) if the
   rest pose looks wrong, then `CMD_MOVE#1#0#25#10#0`.

## 7. Run as a service

```bash
sudo systemctl start hexapod-server
sudo systemctl status hexapod-server         # expect active (running)
sudo journalctl -u hexapod-server -f         # live logs
```
The unit sets `WorkingDirectory`/`PYTHONPATH`, so `params.json` and `point.txt`
are found regardless of cwd. `SupplementaryGroups=i2c spi` grants device access
without running as root.

## 8. Client connection

- Point the stock Freenove client at the printed IP.
- Ports: **5002** commands, **8002** video.
- If the client can't connect, confirm the server bound the right interface
  (`Server address:` line) and that no firewall blocks 5002/8002.

## 9. Rollback / troubleshooting quick hits

| symptom | check |
|---|---|
| `No usable interface address found` | `ROBOT_IFACE` wrong; `ip -br a` to list interfaces |
| `i2cdetect` shows nothing | overlays not applied → reboot; wiring/pullups |
| Servos jitter / buzz | servo power gate state, 50 Hz PWM, battery voltage (`CMD_POWER`) |
| LED disabled in logs | SPI not enabled, or PCB/Pi version combination unsupported |
| Camera stream empty | `v4l2-ctl --list-devices`; set `Camera.device` in params.json |
| `params.json` rewritten oddly | delete it and restart (defaults are re-seeded from `templates/`) |
| Board misdetected | `cat /proc/device-tree/model`, report to `hal.board` |

## 10. Simulate on a workstation (no OPi)

```bash
ROBOT_SIM=1 python3 server/main.py           # stubs log what they would do
ROBOT_SIM=1 python3 tests/smoke_test.py
```