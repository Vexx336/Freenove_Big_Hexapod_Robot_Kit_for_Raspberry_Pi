# opiport — Freenove Big Hexapod on Orange Pi 4 Pro

Port of the upstream Freenove Big Hexapod server from Raspberry Pi to an
Orange Pi 4 Pro (Allwinner A733, sun60iw2, Debian Bookworm arm64).

Upstream target: https://github.com/Freenove/Freenove_Big_Hexapod_Robot_Kit_for_Raspberry_Pi.git @ b7d228c

## Why this fork exists
The upstream code assumes Raspberry Pi: `RPi.GPIO`, `smbus`, `wiringPi`,
and a Pi camera stack. This board needs different GPIO/I2C/SPI access and has no
working Pi camera path (see `hwinfo.py`).

## Layout
- `Code/Server/` — upstream server modules, patched for this board
- `opiport/` — board-specific additions: HAL, kinematics, gait generators,
  calibration tooling, pose scripts, systemd unit

## State at snapshot
Recovered from the robot's SD card on 20261128-080206 after ~2 months powered off.
Contains in-progress work; not reviewed or cleaned. Servo calibration in
`calibration.json` is hardware-specific — do not overwrite blindly.

## Deploy
```sh
sudo bash opiport/deploy/install.sh --prefix /opt/trinity
```

## Voice satellite endpoint
`hexa_sat.py` talks to a realtime harness over WebSocket. The host is **not**
hardcoded — there is no fleet address in this repo. It resolves in this order:

1. `--url ws://host:8099/v1/realtime` on the command line
2. `HEXA_SAT_URL` environment variable
3. `~/.config/hexa-sat/url` — first non-blank, non-comment line
4. otherwise the script exits with `PLACEHOLDER_URL` (`ws://CHANGEME-harness-host:8099/v1/realtime`)

```sh
# one-shot
HEXA_SAT_URL=ws://your-harness-host:8099/v1/realtime python3 hexa_sat.py --probe

# persistent (survives reboot, no shell env needed)
mkdir -p ~/.config/hexa-sat
echo 'ws://your-harness-host:8099/v1/realtime' > ~/.config/hexa-sat/url
```

`--probe` is hardware-only and needs no endpoint. Every other mode refuses to
run against the placeholder rather than silently guessing a host.
