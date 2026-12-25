#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 3 ]; then
  echo "Usage: bash scripts/dispatch_win.sh <branch_name> \"<allowed_path_regex>\" \"<task_prompt>\" [test_scripts...]" >&2
  exit 2
fi

BRANCH="$1"
ALLOW_REGEX="$2"
TASK_PROMPT="$3"
shift 3
TEST_SCRIPTS=("$@")

CODEX_ROOT="/Users/macbook/Documents/Codex"
MAIN="${A2UI_MAIN:-$CODEX_ROOT/A2UI_Gemini_Acceptance_20261217}"
VAULT="${A2UI_VAULT:-$CODEX_ROOT/A2UI_Evidence_Vault}"
WIN_RUNNER='E:\A2UI_Managed_Runner'
WIN_PYTHON='E:\anaconda\python.exe'
CM_PATH="/tmp/cm-a2ui-%r@%h:%p"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=120 -o ServerAliveInterval=30 -o ServerAliveCountMax=10 -o ControlMaster=auto -o "ControlPath=$CM_PATH" -o ControlPersist=30m)

for sock in /tmp/cm-a2ui-*; do
  [ -S "$sock" ] || continue
  ssh -o "ControlPath=$sock" -O check dummy_host >/dev/null 2>&1 || rm -f "$sock"
done

WIN_HOST="${A2UI_WIN_HOST:-}"
if [ -z "$WIN_HOST" ]; then
  for candidate in r9000p r9000pkr 34805@100.110.43.67; do
    if ssh "${SSH_OPTS[@]}" "$candidate" "echo OK" >/dev/null 2>&1; then
      WIN_HOST="$candidate"
      break
    fi
  done
fi
if [ -z "$WIN_HOST" ]; then
  echo "[dispatch_win] ERROR: Unable to connect to Windows runner (r9000p / r9000pkr / 34805@100.110.43.67)" >&2
  exit 1
fi

choose_slot() {
  if [ -n "${DISPATCH_SLOT:-}" ]; then
    echo "$DISPATCH_SLOT"
    return
  fi
  for s in "$CODEX_ROOT/A2UI_slot_b" "$CODEX_ROOT/A2UI_slot_a"; do
    if [ -e "$s/.git" ] && [ -z "$(git -C "$s" status --porcelain 2>/dev/null || true)" ]; then
      local cur_b
      cur_b="$(git -C "$s" rev-parse --abbrev-ref HEAD 2>/dev/null || true)"
      if [ "$cur_b" = "slot-b" ] || [ "$cur_b" = "$BRANCH" ]; then
        echo "$s"
        return
      fi
    fi
  done
  echo ""
}

collect_results() {
  local tmp_pull
  tmp_pull="$(mktemp -d /tmp/a2ui_win_pull.XXXXXX)"
  local pull_b64
  pull_b64="$(python3 - <<'PY'
import base64
code = r'''
import os, sys, tarfile

branch = sys.argv[1]
runner = r"E:\A2UI_Managed_Runner"
out_json = os.path.join(runner, "outbox", branch.replace("/", "__") + ".json")
rel_json = os.path.join(runner, "outbox", *branch.split("/")) + ".json"
patch_path = os.path.join(runner, ".dispatch", "result.patch")
pull_tar = os.path.join(runner, ".dispatch", "pull.tar.gz")

target_json = rel_json if os.path.exists(rel_json) else out_json
if not os.path.exists(target_json):
    sys.stderr.write(f"[win] Result summary not found yet: {target_json}\n")
    sys.exit(3)

with tarfile.open(pull_tar, mode="w:gz", compresslevel=9) as tf:
    tf.add(target_json, arcname="summary.json")
    if os.path.exists(patch_path) and os.path.getsize(patch_path) > 0:
        tf.add(patch_path, arcname="result.patch")
print("PULL_PACKED_OK")
'''
print(base64.b64encode(code.encode("utf-8")).decode("ascii"))
PY
)"
  ssh "${SSH_OPTS[@]}" "$WIN_HOST" "$WIN_PYTHON -X utf8 -c \"import base64,sys; exec(base64.b64decode('$pull_b64').decode())\" \"$BRANCH\"" >/dev/null
  scp "${SSH_OPTS[@]}" "$WIN_HOST:/E:/A2UI_Managed_Runner/.dispatch/pull.tar.gz" "$tmp_pull/pull.tar.gz" >/dev/null

  tar -xzf "$tmp_pull/pull.tar.gz" -C "$tmp_pull"
  mkdir -p "$MAIN/outbox/$(dirname "$BRANCH")" "$VAULT/win_codex_sync/outbox/$(dirname "$BRANCH")"
  cp "$tmp_pull/summary.json" "$MAIN/outbox/${BRANCH}.json"
  cp "$tmp_pull/summary.json" "$VAULT/win_codex_sync/outbox/${BRANCH}.json"

  local passed
  passed="$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print("1" if d.get("passed") else "0")' "$tmp_pull/summary.json")"
  if [ "$passed" != "1" ]; then
    echo "[dispatch_win] Gatekeeper FAILED on Windows. Summary saved to $MAIN/outbox/${BRANCH}.json:" >&2
    cat "$tmp_pull/summary.json" >&2
    python3 -c 'import shutil,sys; shutil.rmtree(sys.argv[1], ignore_errors=True)' "$tmp_pull"
    exit 1
  fi

  if [ -s "$tmp_pull/result.patch" ]; then
    local slot
    slot="$(choose_slot)"
    if [ -n "$slot" ]; then
      git -C "$slot" checkout -B "$BRANCH" main
      git -C "$slot" am --3way "$tmp_pull/result.patch"
      echo "[dispatch_win] Applied verified Windows commit(s) onto '$BRANCH' in $slot"
    else
      local tmp_wt
      tmp_wt="$(mktemp -d /tmp/a2ui_win_am.XXXXXX)"
      git -C "$MAIN" worktree add -B "$BRANCH" "$tmp_wt" main
      git -C "$tmp_wt" am --3way "$tmp_pull/result.patch"
      git -C "$MAIN" worktree remove --force "$tmp_wt"
      echo "[dispatch_win] Applied verified Windows commit(s) onto branch '$BRANCH' in $MAIN"
    fi
    git -C "$MAIN" diff --stat "main...$BRANCH"
  else
    echo "[dispatch_win] Task passed gatekeeper with no file diff."
  fi
  python3 -c 'import shutil,sys; shutil.rmtree(sys.argv[1], ignore_errors=True)' "$tmp_pull"
}

if [ "${DISPATCH_COLLECT_ONLY:-0}" = "1" ]; then
  collect_results
  exit 0
fi

# 1. Cut branch from Mac main & compute lightweight delta vs Windows E:\A2UI_Managed_Runner
MAC_MAIN_SHA="$(git -C "$MAIN" rev-parse main)"
git -C "$MAIN" branch -f "$BRANCH" main
TMP_DIR="$(mktemp -d /tmp/a2ui_dispatch.XXXXXX)"

WIN_MANIFEST_B64="$(python3 - <<'PY'
import base64
code = r'''
import os, sys, json, hashlib, subprocess

runner = r"E:\A2UI_Managed_Runner"
out = {}
if os.path.exists(os.path.join(runner, ".git")):
    r = subprocess.run(["git", "ls-files"], cwd=runner, capture_output=True, text=True, encoding="utf-8", errors="replace")
    for rel in r.stdout.splitlines():
        fp = os.path.join(runner, rel.replace("/", "\\"))
        if os.path.isfile(fp):
            out[rel] = hashlib.sha256(open(fp, "rb").read()).hexdigest()
sys.stdout.write(json.dumps(out))
'''
print(base64.b64encode(code.encode("utf-8")).decode("ascii"))
PY
)"
ssh "${SSH_OPTS[@]}" "$WIN_HOST" "$WIN_PYTHON -X utf8 -c \"import base64; exec(base64.b64decode('$WIN_MANIFEST_B64').decode())\"" > "$TMP_DIR/win_manifest.json"

TESTS_JSON="$(python3 -c 'import json,sys; print(json.dumps(sys.argv[1:]))' "${TEST_SCRIPTS[@]+"${TEST_SCRIPTS[@]}"}")"
python3 - "$MAIN" "$TMP_DIR" "$BRANCH" "$ALLOW_REGEX" "$TASK_PROMPT" "$TESTS_JSON" "$MAC_MAIN_SHA" <<'PY'
import os, sys, json, time, hashlib, tarfile, subprocess

main_dir, tmp_dir, branch, allow_regex, prompt, tests_json, mac_sha = sys.argv[1:8]
win_map = json.load(open(os.path.join(tmp_dir, "win_manifest.json"), "r", encoding="utf-8"))
mac_files = subprocess.check_output(["git", "-C", main_dir, "ls-files"], text=True).splitlines()
mac_set = set(mac_files)

deleted = sorted(set(win_map.keys()) - mac_set)
changed = []
for rel in mac_files:
    fp = os.path.join(main_dir, rel)
    if os.path.isfile(fp):
        h = hashlib.sha256(open(fp, "rb").read()).hexdigest()
        if win_map.get(rel) != h:
            changed.append(rel)

job = {
    "branch": branch,
    "allow_regex": allow_regex,
    "prompt": prompt,
    "tests": json.loads(tests_json),
    "mac_main_sha": mac_sha,
    "deleted": deleted,
    "dispatched_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
}
open(os.path.join(tmp_dir, "job.json"), "w", encoding="utf-8").write(json.dumps(job, ensure_ascii=False, indent=2))

with tarfile.open(os.path.join(tmp_dir, "payload.tar.gz"), "w:gz", compresslevel=9) as tf:
    tf.add(os.path.join(tmp_dir, "job.json"), arcname=".dispatch/job.json")
    for rel in changed:
        tf.add(os.path.join(main_dir, rel), arcname=f"files/{rel}")
print(f"[dispatch_win] Delta payload: {len(changed)} updated, {len(deleted)} deleted ({os.path.getsize(os.path.join(tmp_dir, 'payload.tar.gz'))} bytes)")
PY

# 2. Push delta snapshot via SCP to Windows E:\A2UI_Managed_Runner & launch detached Codex + gatekeeper worker
ssh "${SSH_OPTS[@]}" "$WIN_HOST" "$WIN_PYTHON -X utf8 -c \"import os; os.makedirs(r'E:\\A2UI_Managed_Runner\\.dispatch', exist_ok=True)\""
scp "${SSH_OPTS[@]}" "$TMP_DIR/payload.tar.gz" "$WIN_HOST:/E:/A2UI_Managed_Runner/.dispatch/payload.tar.gz" >/dev/null

LAUNCH_B64="$(python3 - <<'PY'
import base64
code = r'''
import os, sys, tarfile, json, subprocess

runner = r"E:\A2UI_Managed_Runner"
disp = os.path.join(runner, ".dispatch")
outbox = os.path.join(runner, "outbox")
os.makedirs(disp, exist_ok=True)
os.makedirs(outbox, exist_ok=True)

lock_file = os.path.join(disp, "active.pid")
if os.path.exists(lock_file):
    try:
        pid = int(open(lock_file).read().strip())
        chk = subprocess.run(["tasklist", "/FI", f"PID eq {pid}"], capture_output=True, text=True)
        if str(pid) in chk.stdout:
            sys.stderr.write(f"[win] Another managed runner job (PID {pid}) is still active.\n")
            sys.exit(4)
    except ValueError:
        pass

subprocess.run(["git", "checkout", "-B", "main"], cwd=runner, check=True)
subprocess.run(["git", "reset", "--hard", "main"], cwd=runner, check=True)

with tarfile.open(os.path.join(disp, "payload.tar.gz"), mode="r:gz") as tf:
    for m in tf.getmembers():
        if not m.isfile():
            continue
        if m.name == ".dispatch/job.json":
            open(os.path.join(disp, "job.json"), "wb").write(tf.extractfile(m).read())
        elif m.name.startswith("files/"):
            rel = m.name[len("files/"):]
            dst = os.path.join(runner, rel.replace("/", "\\"))
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            open(dst, "wb").write(tf.extractfile(m).read())

job = json.load(open(os.path.join(disp, "job.json"), "r", encoding="utf-8"))
for rel in job.get("deleted", []):
    p = os.path.join(runner, rel.replace("/", "\\"))
    if os.path.isfile(p):
        os.unlink(p)

subprocess.run(["git", "add", "-A"], cwd=runner, check=True)
if subprocess.run(["git", "diff", "--cached", "--quiet"], cwd=runner).returncode != 0:
    subprocess.run(["git", "commit", "-m", f"chore(sync): fast-forward runner main to Mac {job['mac_main_sha'][:10]}"], cwd=runner, check=True)
open(os.path.join(disp, "mac_main_rev"), "w", encoding="utf-8").write(job["mac_main_sha"] + "\n")

branch = job["branch"]
subprocess.run(["git", "checkout", "-B", branch, "main"], cwd=runner, check=True)
subprocess.run(["git", "clean", "-fd", "-e", "node_modules", "-e", "public/assets", "-e", "outbox", "-e", ".dispatch"], cwd=runner, check=True)

for p in [
    os.path.join(outbox, branch.replace("/", "__") + ".json"),
    os.path.join(outbox, *branch.split("/")) + ".json",
    os.path.join(disp, "result.patch"),
]:
    if os.path.exists(p):
        os.unlink(p)

worker_py = os.path.join(disp, "worker.py")
worker_src = """import os, sys, json, time, subprocess

runner = r"E:\\A2UI_Managed_Runner"
disp = os.path.join(runner, ".dispatch")
outbox = os.path.join(runner, "outbox")
lock_file = os.path.join(disp, "active.pid")
open(lock_file, "w").write(str(os.getpid()))

try:
    job = json.load(open(os.path.join(disp, "job.json"), "r", encoding="utf-8"))
    branch = job["branch"]
    allow_regex = job["allow_regex"]
    prompt = job["prompt"]
    tests = job.get("tests", [])

    base_commit = subprocess.check_output(["git", "rev-parse", "main"], cwd=runner, text=True).strip()
    codex_exe = r"E:\\workplace\\博士工作_harness与具身智能\\04_工具与流水线\\CodexCLI\\releases\\0.177.1-x86_64-pc-windows-msvc\\bin\\codex.exe"
    last_msg_file = os.path.join(disp, "last_message.txt")
    full_prompt = (
        f"{prompt}\\n\\n"
        f"[Managed Runner Rules]\\n"
        f"- Allowed modified file path regex: {allow_regex}\\n"
        f"- Do NOT modify files outside the allowed regex.\\n"
        f"- Do NOT delete node_modules or public/assets junctions."
    )
    c_res = subprocess.run(
        [codex_exe, "exec", "--approve-for-me", "-s", "workspace-write", "--trust", "-C", runner, "-o", last_msg_file, full_prompt],
        cwd=runner, capture_output=True, text=True, encoding="utf-8", errors="replace"
    )

    subprocess.run(["git", "add", "-A"], cwd=runner, check=False)
    if subprocess.run(["git", "diff", "--cached", "--quiet"], cwd=runner).returncode != 0:
        subprocess.run(["git", "commit", "-m", f"feat({branch}): managed win codex task"], cwd=runner, check=False)

    bash_exe = r"C:\\Program Files\\Git\\bin\\bash.exe"
    env = os.environ.copy()
    env["PATH"] = r"C:\\Program Files\\nodejs;C:\\Program Files\\Git\\cmd;C:\\Program Files\\Git\\usr\\bin;" + env.get("PATH", "")
    gk_cmd = [bash_exe, "scripts/gatekeeper.sh", allow_regex] + tests
    g_res = subprocess.run(gk_cmd, cwd=runner, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")

    head_commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=runner, text=True).strip()
    diff_stat = subprocess.check_output(["git", "diff", "--stat", "main...HEAD"], cwd=runner, text=True, encoding="utf-8", errors="replace").strip()
    passed = (c_res.returncode == 0 and g_res.returncode == 0)

    if passed and head_commit != base_commit:
        patch_bytes = subprocess.check_output(["git", "format-patch", "--stdout", "--binary", f"{base_commit}..{head_commit}"], cwd=runner)
        open(os.path.join(disp, "result.patch"), "wb").write(patch_bytes)

    last_msg = open(last_msg_file, "r", encoding="utf-8", errors="replace").read() if os.path.exists(last_msg_file) else ""
    summary = {
        "branch": branch,
        "base_commit": base_commit,
        "head_commit": head_commit,
        "allow_regex": allow_regex,
        "tests": tests,
        "codex_exit_code": c_res.returncode,
        "gatekeeper_exit_code": g_res.returncode,
        "gatekeeper_stdout": g_res.stdout[-4000:],
        "gatekeeper_stderr": g_res.stderr[-4000:],
        "diff_stat": diff_stat,
        "last_message": last_msg[-4000:],
        "passed": passed,
        "finished_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    rel_out = os.path.join(outbox, *branch.split("/")) + ".json"
    os.makedirs(os.path.dirname(rel_out), exist_ok=True)
    for dst in [rel_out, os.path.join(outbox, branch.replace("/", "__") + ".json")]:
        open(dst, "w", encoding="utf-8").write(json.dumps(summary, ensure_ascii=False, indent=2))
finally:
    if os.path.exists(lock_file):
        try:
            os.unlink(lock_file)
        except OSError:
            pass
"""
open(worker_py, "w", encoding="utf-8").write(worker_src)

DETACHED = 0x00000008 | 0x00000200
p = subprocess.Popen(
    [r"E:\anaconda\python.exe", "-X", "utf8", worker_py],
    cwd=runner,
    stdin=subprocess.DEVNULL,
    stdout=open(os.path.join(disp, "worker.out.log"), "w", encoding="utf-8"),
    stderr=open(os.path.join(disp, "worker.err.log"), "w", encoding="utf-8"),
    creationflags=DETACHED,
)
print(f"DISPATCHED_WIN_PID={p.pid}")
'''
print(base64.b64encode(code.encode("utf-8")).decode("ascii"))
PY
)"

ssh "${SSH_OPTS[@]}" "$WIN_HOST" "$WIN_PYTHON -X utf8 -c \"import base64; exec(base64.b64decode('$LAUNCH_B64').decode())\""
python3 -c 'import shutil,sys; shutil.rmtree(sys.argv[1], ignore_errors=True)' "$TMP_DIR"

if [ "${DISPATCH_ASYNC:-0}" = "1" ]; then
  echo "[dispatch_win] Dispatched '$BRANCH' asynchronously to $WIN_HOST ($WIN_RUNNER). Run with DISPATCH_COLLECT_ONLY=1 to pull results."
  exit 0
fi

# 3. Poll until outbox/<branch>.json appears, then pull verified patch & summary back to Mac slot
POLL_B64="$(python3 - <<'PY'
import base64
code = r'''
import os, sys
branch = sys.argv[1]
outbox = r"E:\A2UI_Managed_Runner\outbox"
p1 = os.path.join(outbox, *branch.split("/")) + ".json"
p2 = os.path.join(outbox, branch.replace("/", "__") + ".json")
print("READY" if (os.path.exists(p1) or os.path.exists(p2)) else "WAIT")
'''
print(base64.b64encode(code.encode("utf-8")).decode("ascii"))
PY
)"

while true; do
  READY="$(ssh "${SSH_OPTS[@]}" "$WIN_HOST" "$WIN_PYTHON -X utf8 -c \"import base64,sys; exec(base64.b64decode('$POLL_B64').decode())\" \"$BRANCH\"" | tr -d '\r\n')"
  if [ "$READY" = "READY" ]; then
    break
  fi
  sleep 5
done

collect_results
