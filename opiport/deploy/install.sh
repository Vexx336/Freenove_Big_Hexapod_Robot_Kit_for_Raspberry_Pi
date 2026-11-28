#!/usr/bin/env bash
# opiport installer - Freenove Big Hexapod server on Orange Pi 4 Pro (Allwinner A733, Debian/Armbian)
#
# Usage:  sudo bash deploy/install.sh [--prefix /opt/hexapod] [--no-deps] [--no-unit]
#
# Idempotent: safe to re-run. It never deletes existing configuration; it only
# appends missing overlays / replaces its own systemd unit.
set -euo pipefail

PREFIX="/opt/hexapod"
INSTALL_DEPS=1
INSTALL_UNIT=1
UNIT_NAME="hexapod-server.service"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_ROOT="$(dirname "$SCRIPT_DIR")"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --prefix) PREFIX="$2"; shift 2 ;;
        --no-deps) INSTALL_DEPS=0; shift ;;
        --no-unit) INSTALL_UNIT=0; shift ;;
        -h|--help)
            grep '^#' "$0" | sed 's/^# \{0,1\}//'
            exit 0 ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done

log()  { printf '\033[1;34m[install]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[warn]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[error]\033[0m %s\n' "$*" >&2; exit 1; }

[[ $EUID -eq 0 ]] || die "run as root (sudo bash deploy/install.sh)"

# ---------------------------------------------------------------------------
# 1. apt dependencies
# ---------------------------------------------------------------------------
APT_PKGS=(
    python3 python3-pip python3-venv
    python3-numpy
    python3-smbus            # smbus fallback for hal/i2c.py
    python3-libgpiod         # python bindings for libgpiod (hal/gpio.py)
    python3-spidev           # WS2812 over SPI (spi_ledpixel.py)
    python3-opencv           # hal/camera.py cv2/V4L2 backend
    i2c-tools                # i2cdetect/i2cget for bring-up
    gpiod                    # gpiodetect/gpioinfo for line verification
    v4l-utils                # v4l2-ctl, camera device checks
    ffmpeg                   # optional JPEG fallback for hal/camera.py
)

if [[ $INSTALL_DEPS -eq 1 ]]; then
    log "apt-get update"
    DEBIAN_FRONTEND=noninteractive apt-get update -y

    log "installing system packages (idempotent)"
    # shellcheck disable=SC2086
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${APT_PKGS[@]}" \
        || warn "some apt packages failed to install; continuing"
else
    log "skipping apt deps (--no-deps)"
fi

# ---------------------------------------------------------------------------
# 2. python (pip) dependencies
# ---------------------------------------------------------------------------
if [[ $INSTALL_DEPS -eq 1 && -f "$SRC_ROOT/requirements.txt" ]]; then
    log "installing pip requirements"
    # Debian 12+ marks the system env as externally managed; fall back to
    # --break-system-packages only when a plain install refuses.
    PIP_FLAGS=()
    if pip3 install --help 2>/dev/null | grep -q -- '--break-system-packages'; then
        PIP_FLAGS+=(--break-system-packages)
    fi
    pip3 install "${PIP_FLAGS[@]}" -r "$SRC_ROOT/requirements.txt" \
        || warn "pip install reported errors (already-provided apt modules are fine)"
else
    log "skipping pip deps"
fi

# ---------------------------------------------------------------------------
# 3. install the application tree
# ---------------------------------------------------------------------------
log "installing application to $PREFIX"
mkdir -p "$PREFIX"
for sub in server hal templates tests deploy; do
    if [[ -d "$SRC_ROOT/$sub" ]]; then
        mkdir -p "$PREFIX/$sub"
        # copy contents, preserving point.txt etc.; no --delete so local state survives
        cp -a "$SRC_ROOT/$sub/." "$PREFIX/$sub/"
    fi
done
[[ -f "$SRC_ROOT/requirements.txt" ]] && cp -a "$SRC_ROOT/requirements.txt" "$PREFIX/"

# Seed params.json from the template only if none exists yet (never clobber).
if [[ ! -f "$PREFIX/server/params.json" ]]; then
    if [[ -f "$PREFIX/templates/params.json" ]]; then
        cp -a "$PREFIX/templates/params.json" "$PREFIX/server/params.json"
        log "seeded $PREFIX/server/params.json from template"
    fi
fi

# point.txt (servo calibration) lives next to the server modules.
if [[ ! -f "$PREFIX/server/point.txt" && -f "$SRC_ROOT/server/point.txt" ]]; then
    cp -a "$SRC_ROOT/server/point.txt" "$PREFIX/server/point.txt"
fi

chown -R root:root "$PREFIX" 2>/dev/null || true

# ---------------------------------------------------------------------------
# 4. enable i2c + spi (Armbian/BananaPi-style armbianEnv.txt, idempotent)
# ---------------------------------------------------------------------------
enable_overlays() {
    local env_file="$1"; shift
    local overlays="$*"
    [[ -f "$env_file" ]] || return 1
    cp -a "$env_file" "${env_file}.opiport.bak" 2>/dev/null || true

    if grep -q '^overlays=' "$env_file"; then
        local current existing missing=()
        current="$(grep '^overlays=' "$env_file" | head -n1 | cut -d= -f2-)"
        for ov in $overlays; do
            case " $current " in
                *" $ov "*) : ;;
                *) missing+=("$ov") ;;
            esac
        done
        if [[ ${#missing[@]} -gt 0 ]]; then
            local merged
            merged="$(echo "$current ${missing[*]}" | tr -s ' ' | sed 's/^ //;s/ $//')"
            sed -i "s|^overlays=.*|overlays=${merged}|" "$env_file"
            log "added overlays to $env_file: ${missing[*]}"
        else
            log "overlays already present in $env_file"
        fi
    else
        printf 'overlays=%s\n' "$overlays" >> "$env_file"
        log "wrote overlays=$overlays to $env_file"
    fi
    return 0
}

I2C_SPI_DONE=0
for env_file in /boot/armbianEnv.txt /boot/firmware/armbianEnv.txt /boot/uEnv.txt; do
    if enable_overlays "$env_file" i2c1 i2c0 spi-spidev; then
        I2C_SPI_DONE=1
        break
    fi
done

if [[ $I2C_SPI_DONE -eq 0 ]]; then
    warn "no /boot/armbianEnv.txt found - enable I2C/SPI manually."
    warn "  OPi 4 Pro: set 'overlays=i2c1 i2c0 spi-spidev' in your boot env, then reboot."
    warn "  Verify with: i2cdetect -l && ls /dev/spidev* /dev/i2c-*"
fi

# Make the i2c/spi device nodes group-accessible to a non-root service user.
I2C_GROUP="i2c"
getent group "$I2C_GROUP" >/dev/null || groupadd --system "$I2C_GROUP" || true
cat >/etc/udev/rules.d/99-opiport-i2c.rules <<'EOF'
# opiport: let the hexapod service user reach I2C and SPI without root
KERNEL=="i2c-[0-9]*", GROUP="i2c", MODE="0660"
SUBSYSTEM=="spidev", GROUP="spi", MODE="0660"
EOF
getent group spi >/dev/null || groupadd --system spi || true
udevadm control --reload-rules 2>/dev/null || true
udevadm trigger 2>/dev/null || true

# ---------------------------------------------------------------------------
# 5. systemd unit (headless server)
# ---------------------------------------------------------------------------
if [[ $INSTALL_UNIT -eq 1 ]]; then
    log "writing /etc/systemd/system/$UNIT_NAME"
    cat >"/etc/systemd/system/$UNIT_NAME" <<EOF
[Unit]
Description=Freenove Big Hexapod server (Orange Pi 4 Pro port)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
WorkingDirectory=$PREFIX/server
Environment=PYTHONPATH=$PREFIX:$PREFIX/server
Environment=PYTHONUNBUFFERED=1
# Bind to the network interface carrying the default route (override here if needed):
#Environment=ROBOT_IFACE=wlan0
ExecStart=/usr/bin/python3 $PREFIX/server/main.py
Restart=on-failure
RestartSec=3
# GPIO/I2C/SPI access is granted via udev groups above; no root required.
SupplementaryGroups=i2c spi
# Modest hardening that keeps device access working:
NoNewPrivileges=true
ProtectSystem=full
ProtectHome=true
PrivateTmp=true

[Install]
WantedBy=multi-user.target
EOF

    systemctl daemon-reload
    systemctl enable "$UNIT_NAME" >/dev/null
    log "unit enabled (not started - run BRINGUP.md checks first)"
    log "  start:  sudo systemctl start $UNIT_NAME"
    log "  status: sudo systemctl status $UNIT_NAME"
    log "  logs:   sudo journalctl -u $UNIT_NAME -f"
else
    log "skipping systemd unit (--no-unit)"
fi

cat <<EOF

[install] done.
  Tree:     $PREFIX
  Server:   python3 $PREFIX/server/main.py          (headless, ports 5002/8002)
  Sim mode: ROBOT_SIM=1 python3 $PREFIX/tests/smoke_test.py
  Reboot to activate the I2C/SPI overlays, then follow BRINGUP.md.
EOF