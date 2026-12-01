#!/usr/bin/env python3
"""Independent audit of ported opiport files, driven by the skynet coder.

Retries transient 502/503 (the 35B llama-server cycles). Reviews each
high-risk file with qwen3.6-coder:35b and prints real findings only.
"""
import json, sys, time, urllib.request, urllib.error, os

# The environment routes HTTP(S) through OpenClaw's egress proxy, which cannot
# reach private tailnet IPs -> urllib gets an instant 502. Bypass proxies for
# this internal call (curl already does).
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

ROOT = os.environ.get("OPIPORT_ROOT", "/root/.openclaw/workspace/hexapod/opiport")

# Never hardcode a fleet address in a published repo. Resolution order:
#   $SKYNET_CODER_URL  ->  ~/.config/opiport/coder_url  ->  loud placeholder.
# The local file lives outside the repo, so it survives a fresh clone and this
# file stays safe to publish.
PLACEHOLDER_ENDPOINT = "http://CHANGEME-coder-host:18085/v1/chat/completions"


def _config_endpoint():
    path = os.path.expanduser("~/.config/opiport/coder_url")
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith("#"):
                    return line
    except OSError:
        pass
    return None


ENDPOINT = (os.environ.get("SKYNET_CODER_URL")
            or _config_endpoint()
            or PLACEHOLDER_ENDPOINT)

if "CHANGEME" in ENDPOINT:
    sys.exit("no coder endpoint configured: set SKYNET_CODER_URL or "
             "~/.config/opiport/coder_url (see README)")

MODEL = "qwen3.6-coder:35b"

FILES = [
    "hal/__init__.py", "hal/board.py", "hal/gpio.py", "hal/i2c.py", "hal/camera.py",
    "server/server.py", "server/control.py", "server/main.py", "server/parameter.py",
    "server/led.py", "tests/smoke_test.py",
]

BRIEF = """You are an independent senior code auditor. Review the file below from a robot-server port (Raspberry Pi -> Orange Pi 4 Pro, Allwinner A733). The port MUST abstract all hardware behind a `hal/` package.

Check specifically and ONLY report REAL defects (not style nits):
1. Forbidden imports anywhere: gpiozero, RPi.GPIO, pigpio, picamera2, libcamera. Note if a non-hal/ file imports them, or if hal/ leaks board-specific imports without a guard.
2. Logic/correctness bugs: off-by-one, wrong operator, wrong constant, race conditions, unclosed sockets/files/handles, resource leaks.
3. Error handling: bare excepts that swallow real errors, exceptions that would crash on non-Pi hardware.
4. Security: command injection, path traversal, unsafe eval/exec, unbounded reads.
5. Concurrency: threading races, deadlocks, shared state without locks.

Output a JSON array. Each item: {"severity":"high|medium|low","file":"...","line":<int or 0>,"issue":"...","fix":"..."}.
If you find nothing real, output exactly [].

FILE: %s
```python
%s
```
Respond with ONLY the JSON array.
"""

def review(path, attempts=6):
    full = os.path.join(ROOT, path)
    with open(full) as fh:
        src = fh.read()
    body = json.dumps({
        "model": MODEL,
        "messages": [{"role": "user", "content": BRIEF % (path, src)}],
        "max_tokens": 2500, "temperature": 0,
    }).encode()
    last = None
    for i in range(attempts):
        req = urllib.request.Request(ENDPOINT, data=body, headers={"Content-Type": "application/json"})
        try:
            with _NO_PROXY_OPENER.open(req, timeout=600) as resp:
                out = json.load(resp)
            return {"file": path, "raw": out["choices"][0]["message"]["content"]}
        except urllib.error.HTTPError as e:
            last = f"HTTP {e.code}"
            time.sleep(6 * (i + 1))
        except Exception as e:
            last = str(e)
            time.sleep(6 * (i + 1))
    return {"file": path, "error": last, "raw": None}

def parse(raw):
    if raw is None:
        return []
    t = raw.strip()
    if "```" in t:
        parts = t.split("```")
        for p in parts:
            p = p.strip()
            if p.startswith("["):
                t = p; break
            if p.lower().startswith("json"):
                t = p[4:]; break
    i = t.find("["); j = t.rfind("]")
    if i == -1 or j == -1:
        return None
    try:
        return json.loads(t[i:j+1])
    except Exception:
        return None

def main():
    all_findings = []
    # Resume: skip files already present in the results file.
    done = set()
    try:
        with open("/tmp/audit_opiport_results.txt") as fh:
            for line in fh:
                for p in FILES:
                    if line.startswith("[" + p + "]"):
                        done.add(p)
    except OSError:
        pass
    mode = "w" if not done else "a"
    out = open("/tmp/audit_opiport_results.txt", mode)
    rprint = lambda *a: print(*a, file=out, flush=True)
    if not done:
        rprint("=== OPIPORT INDEPENDENT AUDIT (qwen3.6-coder:35b @ skynet:18085) ===\n")
    for path in FILES:
        if path in done:
            continue
        r = review(path)
        if r.get("error"):
            rprint(f"[{path}] ERROR: {r['error']}")
            continue
        items = parse(r["raw"])
        if items is None:
            rprint(f"[{path}] UNPARSEABLE; raw head:\n{r['raw'][:600]}\n")
            continue
        if not items:
            rprint(f"[{path}] clean (no findings)")
        for it in items:
            it["file"] = it.get("file") or path
            all_findings.append(it)
            rprint(f"[{it.get('severity','?').upper()}] {it.get('file')}:{it.get('line',0)} {it.get('issue')}")
            if it.get("fix"):
                rprint(f"        fix: {it['fix']}")
        rprint()
    rprint("=== finished pass ===")
    out.close()

if __name__ == "__main__":
    main()