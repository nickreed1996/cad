#!/usr/bin/env python3
"""Saved model state of Qwen Code's fixed prefix (D-43).

  prefix_template.py build                  capture, verify, build and save; writes the manifest
  prefix_template.py restore SLOT           restore the template into idle SLOT; exit 1 if it cannot
  prefix_template.py pin SETTINGS SLOT      make every request of a run go to SLOT (id_slot)
  prefix_template.py watch SLOT OUT RESTORED  write "reused processed" for the first request
  prefix_template.py free [SLOT]            erase idle slots no run holds, or this one slot

The saved state continues only from its exact last token, so the prefix must be the first tokens of the
full request. It ends at the end of the system message: all that changes per task comes after it.
"""
import fcntl, hashlib, http.server, json, os, pathlib, shutil, subprocess, sys, threading, time
import urllib.error, urllib.request

REPO = pathlib.Path(__file__).resolve().parent.parent.parent
SANDBOX = pathlib.Path.home() / "sandbox/qwen-agent"
MANIFEST = REPO / "tools/local-agent/prefix-template.json"
WORK = pathlib.Path.home() / "src/.tasks" / REPO.name
IMAGE = "qwen-agent"
SLOTS = 4
PROMPT = ("Read QWEN.md. Then complete tasks/{}.md. If it has a Feedback section, address the newest "
          "feedback first. Build and run all tests before you stop.")


def env():
    out = {}
    for line in (SANDBOX / "qwen.env").read_text().splitlines():
        if "=" in line and not line.startswith("#"):
            key, value = line.split("=", 1)
            out[key] = value
    return out


ENV = env()
BASE = ENV["OPENAI_BASE_URL"].removesuffix("/v1")


def call(path, body=None, timeout=600):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data, headers={
        "Authorization": "Bearer " + ENV["OPENAI_API_KEY"], "Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as reply:
        return json.load(reply)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def setup_values():
    """What a template depends on and this machine can read. The KV cache type is not in the API."""
    props = call("/props")
    image = subprocess.run(["docker", "inspect", IMAGE, "-f", "{{.Id}}"], capture_output=True, text=True,
                           check=True).stdout.strip()
    return {"model_path": props["model_path"], "model_ftype": props["model_ftype"],
            "llama_build": props["build_info"], "image_id": image,
            "settings_sha256": sha((SANDBOX / "settings.json").read_bytes()),
            "qwen_md_sha256": sha((REPO / "QWEN.md").read_bytes()),
            # Qwen Code loads AGENTS.md into the system message too (after QWEN.md), so an edit to it
            # changes the prefix (found 2026-11-10: every run after the 13:05 AGENTS.md edit ran cold).
            "agents_md_sha256": sha((REPO / "AGENTS.md").read_bytes())}


class Capture(http.server.BaseHTTPRequestHandler):
    bodies = []

    def log_message(self, *_):
        pass

    def do_POST(self):
        Capture.bodies.append(json.loads(self.rfile.read(int(self.headers["content-length"]))))
        reply = b'{"error":{"message":"capture stop","type":"invalid_request_error","code":400}}'
        self.send_response(400)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)


def capture(task, window, port, folder):
    """The first request Qwen Code sends for this task. The fake server stops the run there."""
    clone = folder / task
    subprocess.run(["git", "clone", "-q", "--no-hardlinks", str(REPO), str(clone)], check=True)
    subprocess.run(["git", "-C", str(clone), "checkout", "-q", "-b", "local/" + task], check=True)
    settings = json.loads((SANDBOX / "settings.json").read_text())
    settings["model"]["generationConfig"]["contextWindowSize"] = window
    path = folder / (task + "-settings.json")
    path.write_text(json.dumps(settings))
    Capture.bodies.clear()
    subprocess.run(["timeout", "120", "docker", "run", "--rm", "--env-file", str(SANDBOX / "qwen.env"),
                    "-e", f"OPENAI_BASE_URL=http://127.0.0.1:{port}/v1",
                    "-v", f"{path}:/home/ubuntu/.qwen/settings.json:ro", "-v", f"{clone}:/work",
                    "--network", "host", IMAGE, "--yolo", "-p", PROMPT.format(task)],
                   capture_output=True, check=False)
    if not Capture.bodies:
        sys.exit("capture failed: Qwen Code sent no request")
    return Capture.bodies[0]


def prefix_tokens(first, second):
    if first["tools"] != second["tools"] or first["messages"][0] != second["messages"][0]:
        sys.exit("the system message or the tools differ between tasks: move the dynamic part out first")
    if first["messages"][0]["role"] != "system" or first["messages"][1]["role"] != "user":
        sys.exit("the first request is not system then user")
    render = lambda r, n: call("/apply-template", {"messages": r["messages"][:n], "tools": r["tools"]})["prompt"]
    full = render(first, len(first["messages"]))
    system_only = render(first, 1)
    common = len(os.path.commonprefix([full, system_only]))
    end = "<|im_end|>\n"
    cut = full.rfind(end, 0, common) + len(end)
    tokenize = lambda text: call("/tokenize", {"content": text, "add_special": True, "parse_special": True})["tokens"]
    tokens = tokenize(full[:cut])
    for request in (first, second):
        whole = tokenize(render(request, len(request["messages"])))
        if whole[:len(tokens)] != tokens or len(whole) <= len(tokens):
            sys.exit("the prefix is not the first tokens of the full request")
    return tokens


def claim_slot():
    (WORK / "slots").mkdir(parents=True, exist_ok=True)
    states = call("/slots")
    for slot in range(SLOTS):
        lock = open(WORK / "slots" / f"{slot}.lock", "w")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            lock.close()
            continue
        if not states[slot]["is_processing"]:
            return slot, lock
        lock.close()
    sys.exit("no free slot")


def build():
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Capture)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    folder = WORK / "capture"
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    # Different task, branch and window: the prefix must not depend on them.
    first = capture("T-CAPTURE-A", 131072, server.server_port, folder)
    second = capture("T-CAPTURE-B", 32768, server.server_port, folder)
    server.shutdown()
    shutil.rmtree(folder, ignore_errors=True)
    tokens = prefix_tokens(first, second)
    digest = sha(json.dumps(tokens, separators=(",", ":")).encode())[:12]
    name = f"qwen-prefix-{digest}.bin"
    slot, lock = claim_slot()
    call(f"/slots/{slot}?action=erase", {})
    done = call("/completion", {"prompt": tokens, "n_predict": 0, "cache_prompt": True, "id_slot": slot})
    if done["tokens_evaluated"] != len(tokens) or done["timings"]["prompt_n"] != len(tokens):
        sys.exit(f"the template did not process the whole prefix: {done['timings']}")
    saved = call(f"/slots/{slot}?action=save", {"filename": name})
    call(f"/slots/{slot}?action=erase", {})
    lock.close()
    version = subprocess.run(["docker", "run", "--rm", "--entrypoint", "qwen", IMAGE, "--version"],
                             capture_output=True, text=True, check=True).stdout.strip()
    MANIFEST.write_text(json.dumps({
        "file": name, "tokens": len(tokens), "bytes": saved["n_written"],
        "built": time.strftime("%Y-%m-%d"), "qwen_version": version,
        "kv_cache_type": "not readable through the API; rebuild by hand if -ctk or -ctv change",
        "system_sha256": sha(json.dumps(first["messages"][0], sort_keys=True).encode()),
        "tools_sha256": sha(json.dumps(first["tools"], sort_keys=True).encode()),
        **setup_values()}, indent=2) + "\n")
    print(f"{name}: {len(tokens)} tokens, {done['timings']['prompt_ms'] / 1000:.0f} s to build")


def restore(slot):
    if not MANIFEST.exists():
        sys.exit("no template: run tools/local-agent/prefix_template.py build")
    manifest = json.loads(MANIFEST.read_text())
    stale = [k for k, v in setup_values().items() if manifest.get(k) != v]
    if stale:
        sys.exit("template is stale (" + ", ".join(stale) + "): run tools/local-agent/prefix_template.py build")
    if call("/slots")[slot]["is_processing"]:
        sys.exit(f"slot {slot} is busy")
    done = call(f"/slots/{slot}?action=restore", {"filename": manifest["file"]})
    if done["n_restored"] != manifest["tokens"]:
        sys.exit(f"restored {done['n_restored']} tokens, expected {manifest['tokens']}")
    print(f"slot {slot}: restored {done['n_restored']} tokens in {done['timings']['restore_ms']:.0f} ms")


def free(only=None):
    """The server keeps idle sessions (--no-cache-idle-slots), so a finished run's session stays in the shared
    pool until it is erased. With no slot: every idle slot whose lock no run holds."""
    states = call("/slots")
    for slot in ([only] if only is not None else range(SLOTS)):
        if states[slot]["is_processing"]:
            continue
        if only is None:
            (WORK / "slots").mkdir(parents=True, exist_ok=True)
            lock = open(WORK / "slots" / f"{slot}.lock", "w")
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                lock.close()
                continue
            call(f"/slots/{slot}?action=erase", {})
            lock.close()
        else:
            call(f"/slots/{slot}?action=erase", {})


def pin(settings, slot):
    path = pathlib.Path(settings)
    data = json.loads(path.read_text())
    data["model"]["generationConfig"]["extra_body"] = {"id_slot": slot}
    path.write_text(json.dumps(data, indent=2))


def watch(slot, out, restored):
    tokens = json.loads(MANIFEST.read_text())["tokens"] if restored and MANIFEST.exists() else -1
    before = call("/slots")[slot].get("id_task")
    while True:
        state = call("/slots")[slot]
        if state["is_processing"] and state.get("id_task") != before:
            task = state["id_task"]
            break
        time.sleep(0.25)
    while state["is_processing"] and state.get("id_task") == task:
        reused = int(state["n_prompt_tokens_cache"] == tokens)
        pathlib.Path(out).write_text(f"{reused} {state['n_prompt_tokens_processed']}\n")
        time.sleep(0.25)
        state = call("/slots")[slot]


if __name__ == "__main__":
    command = sys.argv[1] if len(sys.argv) > 1 else ""
    if command == "build":
        build()
    elif command == "restore":
        restore(int(sys.argv[2]))
    elif command == "free":
        free(int(sys.argv[2]) if len(sys.argv) > 2 else None)
    elif command == "pin":
        pin(sys.argv[2], int(sys.argv[3]))
    elif command == "watch":
        watch(int(sys.argv[2]), sys.argv[3], sys.argv[4] == "1")
    else:
        sys.exit(__doc__)
