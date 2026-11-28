#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hexa_sat.py — hexapod voice satellite for the Gridstream harness.

Same wire protocol as projects/kabar-satellite, adapted to the hexapod's hardware:

  audio in/out : card 1 (`sndi2s4`, ES8389 codec) -- NOT HDMI card 0
  mic          : arecord -D plughw:1,0 -f S16_LE -r 16000 -c 1
  speaker      : aplay on stdin, -D plughw:1,0 -r 24000
  camera       : none present (see /opt/hexapod/hwinfo.py) -- vision disabled
  gestures     : optional post-reply body language via /opt/hexapod/pose.py

Protocol (from gridstream capabilities/session.py):
  out: {"type":"conversation.item.create","item":{...,"addressed":true,
        "content":[{"type":"input_audio","audio":"<b64 pcm16>","format":"pcm16"}]}}
  in : "response.audio.delta" | "response.text.delta" |
       "response.audio_transcript.delta"

     python3 hexa_sat.py --probe            # hardware only, no network
     python3 hexa_sat.py --say "text"       # local TTS check via harness
     python3 hexa_sat.py --listen           # one capture+send+play turn
     python3 hexa_sat.py                    # full loop with wake gate
"""
import argparse
import asyncio
import base64
import json
import os
import shutil
import subprocess
import sys
import time
import wave

IN_RATE = 16000
OUT_RATE = 24000
MIC_DEV = "plughw:1,0"
SPK_DEV = "plughw:1,0"
SOURCE = "hexapod"

# ---- endpoint ----------------------------------------------------------------
# The harness endpoint is deliberately NOT hardcoded. Resolution order:
#   1. --url on the command line
#   2. $HEXA_SAT_URL
#   3. ~/.config/hexa-sat/url  (first non-blank, non-comment line)
#   4. PLACEHOLDER -> the script refuses to start rather than guess a host
PLACEHOLDER_URL = "ws://CHANGEME-harness-host:8099/v1/realtime"


def _config_url():
    """Read the endpoint from ~/.config/hexa-sat/url, or None."""
    path = os.path.expanduser("~/.config/hexa-sat/url")
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith("#"):
                    return line
    except OSError:
        pass
    return None


DEFAULT_URL = (os.environ.get("HEXA_SAT_URL")
               or _config_url()
               or PLACEHOLDER_URL)


def log(msg):
    print("[hexa_sat %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


# ---- audio -------------------------------------------------------------------

def capture(seconds, path="/tmp/hexa_in.wav"):
    """Record mono S16_LE via arecord. Returns bytes or None."""
    cmd = ["arecord", "-q", "-D", MIC_DEV, "-f", "S16_LE",
           "-r", str(IN_RATE), "-c", "1", "-d", str(seconds), path]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(path):
        log("capture failed: %s" % (r.stderr.strip()[:200],))
        return None
    with open(path, "rb") as f:
        f.seek(44)          # skip the RIFF header
        return f.read()


def level(pcm):
    """Rough RMS of S16_LE bytes, for an energy gate."""
    if not pcm:
        return 0.0
    import struct
    n = len(pcm) // 2
    if not n:
        return 0.0
    vals = struct.unpack("<%dh" % n, pcm[:n * 2])
    return (sum(v * v for v in vals) / n) ** 0.5


class Player:
    """aplay on stdin, one process per reply chunk-stream."""

    def __init__(self, device=SPK_DEV, rate=OUT_RATE):
        self.device = device
        self.rate = rate
        self.proc = None

    def start(self):
        self.stop()
        self.proc = subprocess.Popen(
            ["aplay", "-q", "-D", self.device, "-f", "S16_LE",
             "-r", str(self.rate), "-c", "1", "-"],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)

    def put(self, pcm):
        try:
            if self.proc is None or self.proc.poll() is not None:
                self.start()
            self.proc.stdin.write(pcm)
            self.proc.stdin.flush()
        except Exception as e:  # never let playback kill the reply path
            log("play chunk dropped: %r" % (e,))

    def stop(self):
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.kill()
            except Exception:
                pass
            self.proc = None


# ---- protocol ----------------------------------------------------------------

async def one_turn(url, pcm, device=SPK_DEV, timeout=45.0):
    """Send one utterance, play the reply. Returns the transcript/reply text."""
    import websockets

    player = Player(device=device)
    reply_buf = []
    heard_buf = []
    got_audio = False

    payload = {
        "type": "conversation.item.create",
        "item": {
            "type": "message",
            "role": "user",
            "input_kind": "user_speech",
            "source": SOURCE,
            "addressed": True,
            "meta": {"sample_rate": IN_RATE, "bytes": len(pcm),
                     "captured_at": time.time(), "push_to_talk": True},
            "content": [{"type": "input_audio",
                         "audio": base64.b64encode(pcm).decode("ascii"),
                         "format": "pcm16"}],
        },
    }

    try:
        async with websockets.connect(url, max_size=None,
                                      ping_interval=20, ping_timeout=20) as ws:
            await ws.send(json.dumps(payload))
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    raw = await asyncio.wait_for(ws.recv(),
                                                 timeout=max(0.1, deadline - time.monotonic()))
                except asyncio.TimeoutError:
                    break
                ev = json.loads(raw)
                t = ev.get("type", "")
                if t == "response.audio.delta":
                    chunk = ev.get("delta")
                    if chunk:
                        player.put(base64.b64decode(chunk))
                        got_audio = True
                elif t in ("response.text.delta", "response.audio_transcript.delta"):
                    d = ev.get("delta") or ""
                    if d:
                        (heard_buf if t == "response.audio_transcript.delta"
                         else reply_buf).append(d)
                elif t in ("response.done", "response.completed"):
                    break
    except Exception as e:
        log("turn failed: %r" % (e,))
    finally:
        # let aplay finish whatever is queued
        await asyncio.sleep(0.3)
        player.stop()

    return {"reply": "".join(reply_buf).strip(),
            "transcript": "".join(heard_buf).strip(),
            "audio": got_audio}


async def text_turn(url, text, device=SPK_DEV, timeout=90.0):
    """Send input_text (no mic/STT needed). Proves harness turn + reply audio."""
    import websockets

    player = Player(device=device)
    reply_buf, heard_buf, events = [], [], []
    got_audio = False

    payload = {
        "type": "conversation.item.create",
        "item": {
            "type": "message",
            "role": "user",
            "input_kind": "user_speech",
            "source": SOURCE,
            "addressed": True,
            "content": [{"type": "input_text", "text": text}],
        },
    }
    try:
        async with websockets.connect(url, max_size=None,
                                      ping_interval=20, ping_timeout=20) as ws:
            await ws.send(json.dumps(payload))
            log("sent text turn: %r" % text)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    raw = await asyncio.wait_for(
                        ws.recv(), timeout=max(0.1, deadline - time.monotonic()))
                except asyncio.TimeoutError:
                    break
                ev = json.loads(raw)
                t = ev.get("type", "")
                events.append(t)
                if t == "response.audio.delta":
                    c = ev.get("delta")
                    if c:
                        player.put(base64.b64decode(c))
                        got_audio = True
                elif t in ("response.text.delta", "response.audio_transcript.delta"):
                    d = ev.get("delta") or ""
                    if d:
                        (heard_buf if t == "response.audio_transcript.delta"
                         else reply_buf).append(d)
                elif t in ("response.done", "response.completed", "session.done"):
                    break
    except Exception as e:
        log("text turn failed: %r" % (e,))
    finally:
        await asyncio.sleep(0.3)
        player.stop()

    return {"reply": "".join(reply_buf).strip(),
            "transcript": "".join(heard_buf).strip(),
            "audio_chunks_played": got_audio,
            "events_seen": sorted(set(events))}


# ---- hardware probe ----------------------------------------------------------

def probe():
    print("=== hexapod satellite hardware probe ===")
    out = subprocess.run(["aplay", "-l"], capture_output=True, text=True).stdout
    print("playback cards:\n%s" % (out.strip() or "  none"))
    cap = subprocess.run(["arecord", "-l"], capture_output=True, text=True).stdout
    print("capture cards:\n%s" % (cap.strip() or "  none"))

    print("\naudio out test (0.4 s, 440 Hz):")
    r = subprocess.run(["speaker-test", "-c", "1", "-t", "sine", "-f", "440",
                        "-l", "1", "-p", "1", "-D", SPK_DEV],
                       capture_output=True, text=True, timeout=15)
    print("  rc=%d  (0 = the codec accepted the stream)" % r.returncode)

    print("\naudio in test (1 s):")
    pcm = capture(1)
    if pcm:
        print("  captured %d bytes, RMS %.1f" % (len(pcm), level(pcm)))
        print("  (speak into it now and re-run to compare RMS)")
    else:
        print("  capture FAILED")

    print("\ncamera: %s" % ("present" if os.path.exists("/dev/video0")
                            else "ABSENT (no /dev/video0)"))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--probe", action="store_true")
    ap.add_argument("--listen", action="store_true", help="one capture/send/play turn")
    ap.add_argument("--say", metavar="TEXT", help="speak a synthetic utterance")
    ap.add_argument("--text", metavar="TEXT",
                    help="send a TEXT turn (no mic, no STT) to prove the turn path")
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--loop", action="store_true",
                    help="continuous listen/answer loop (for the systemd unit)")
    ap.add_argument("--gate", type=float, default=0.0,
                    help="RMS above this counts as speech. 0 = auto-calibrate "
                         "from measured room noise (recommended)")
    ap.add_argument("--gate-factor", type=float, default=2.5,
                    help="auto gate = noise_floor * this")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--device", default=SPK_DEV)
    args = ap.parse_args()

    if args.probe:
        return probe()

    if "CHANGEME" in args.url:
        ap.error("no harness endpoint configured. Set HEXA_SAT_URL, write the "
                 "URL to ~/.config/hexa-sat/url, or pass --url "
                 "(e.g. --url ws://harness-host:8099/v1/realtime)")

    if args.text:
        res = asyncio.run(text_turn(args.url, args.text, device=args.device))
        print(json.dumps(res, indent=2))
        return 0

    if args.say:
        # espeak-ng may be absent on the robot; fall back to a plain tone so the
        # WIRE path (send -> harness -> reply audio) can still be proven.
        tmp = "/tmp/hexa_say.wav"
        have_espeak = False
        for exe in ("espeak-ng", "espeak"):
            if not shutil.which(exe):
                continue
            r = subprocess.run([exe, "-w", tmp, args.say], capture_output=True)
            if r.returncode == 0 and os.path.exists(tmp):
                have_espeak = True
                break
        if not have_espeak:
            log("no espeak on box; sending a 440 Hz tone to prove the wire path")
            if shutil.which("sox"):
                subprocess.run(["sox", "-n", "-r", str(IN_RATE), "-c", "1",
                                "-t", "wav", tmp, "synth", "1.5", "sine", "440"],
                               capture_output=True)
            else:
                # last resort: raw silence, just to prove the socket handshake
                import struct
                with wave.open(tmp, "wb") as w:
                    w.setnchannels(1); w.setsampwidth(2); w.setframerate(IN_RATE)
                    w.writeframes(b"\x00\x00" * int(IN_RATE * 1.0))
                log("neither espeak nor sox; sending 1 s of silence")
            if not os.path.exists(tmp):
                log("sox unavailable too; cannot synthesise")
                return 1
        with wave.open(tmp) as w:
            rate = w.getframerate()
            raw = w.readframes(w.getnframes())
        if rate != IN_RATE:
            r = subprocess.run(["sox", tmp, "-r", str(IN_RATE), "-c", "1",
                                "-t", "raw", "-"], capture_output=True)
            raw = r.stdout
        res = asyncio.run(one_turn(args.url, raw, device=args.device))
        print(json.dumps(res, indent=2))
        return 0

    if args.listen:
        log("listening %.1fs" % args.seconds)
        pcm = capture(int(args.seconds))
        if not pcm or level(pcm) < 20:
            log("nothing heard (RMS %.1f below gate)" % level(pcm or b""))
            return 1
        log("sending %d bytes (RMS %.1f)" % (len(pcm), level(pcm)))
        res = asyncio.run(one_turn(args.url, pcm, device=args.device))
        print(json.dumps(res, indent=2))
        return 0

    if args.loop:
        return run_loop(args)

    ap.print_help()
    return 2


def led(cmd, *a):
    """Best-effort LED feedback. Never fatal."""
    try:
        subprocess.run([sys.executable, "/opt/hexapod/hexa_led.py", cmd] + list(a),
                       capture_output=True, timeout=8)
    except Exception:
        pass


def measure_noise(seconds=2, samples=4):
    """Median RMS of quiet room, so the gate adapts to this room's floor."""
    vals = []
    for _ in range(samples):
        pcm = capture(seconds)
        if pcm:
            vals.append(level(pcm))
    if not vals:
        return 0.0
    vals.sort()
    return vals[len(vals) // 2]


def run_loop(args):
    """Listen continuously, answer when there is speech, feed back on the LEDs."""
    log("loop starting: url=%s" % args.url)
    led("solid", "0", "0", "32")     # dim blue = calibrating

    gate = args.gate
    if gate <= 0:
        floor = measure_noise()
        gate = max(1200.0, floor * args.gate_factor)
        log("noise floor %.0f RMS -> gate %.0f" % (floor, gate))
    else:
        log("fixed gate %.0f RMS" % gate)

    led("solid", "0", "0", "32")     # idle and listening
    idle_since = time.monotonic()

    while True:
        try:
            pcm = capture(int(args.seconds))
        except Exception as e:
            log("capture error: %r" % (e,))
            time.sleep(1)
            continue

        if not pcm:
            time.sleep(0.5)
            continue

        lv = level(pcm)
        if lv < gate:
            time.sleep(0.1)
            continue

        log("heard speech (RMS %.0f > gate %.0f) -> sending" % (lv, gate))
        led("solid", "0", "48", "0")    # green = thinking
        try:
            res = asyncio.run(one_turn(args.url, pcm, device=args.device))
        except Exception as e:
            log("turn error: %r" % (e,))
            led("solid", "48", "0", "0")
            time.sleep(2)
            led("solid", "0", "0", "32")
            continue

        if res.get("reply") or res.get("audio"):
            log("answered: %r" % (res.get("reply", "")[:120],))
        else:
            log("no reply produced (empty turn)")
        led("solid", "0", "0", "32")    # back to idle
        time.sleep(0.4)


if __name__ == "__main__":
    sys.exit(main())
