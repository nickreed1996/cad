#!/usr/bin/env bash
# Usage: AGENTS=N tools/local-agent/run-task.sh T-001
# AGENTS: runs sharing the model server now (1 to 4, default 2). The server has one
# 131,072-token pool, so each run may use 131072 / AGENTS: 131k, 65k, 43k or 32k.
# Runs the local agent on one task in an isolated clone, records the time,
# and fetches the result branch local/T-001 into this repository.
set -euo pipefail
TASK="$1"
REPO="$(git rev-parse --show-toplevel)"
NAME="$(basename "$REPO")"
WORK="$HOME/src/.tasks/$NAME"
TASKDIR="$WORK/$TASK"
LOG="$WORK/logs/$TASK-$(date +%Y%m%d-%H%M%S).log"
SANDBOX="$HOME/sandbox/qwen-agent"
TIMEOUT="${TIMEOUT:-3600}"
AGENTS="${AGENTS:-2}"
case "$AGENTS" in 1|2|3|4) ;; *) echo "AGENTS must be 1 to 4"; exit 2 ;; esac
# Qwen Code stops a session at window - 23000 (hard limit) and compacts at window - 33000
# (0.85 * window when that is not positive). So 2 and 3 agents ask for their share + 23000.
# A window from 33,001 to 61,049 compacts earlier than 32,768 does: never use one.
case "$AGENTS" in
  1) CONTEXT=131072 ;;
  2) CONTEXT=88536 ;;
  3) CONTEXT=66690 ;;
  4) CONTEXT=32768 ;;
esac

# Check the model. If it is down and this machine has an llm-tunnel SSH alias, start the tunnel.
set -a; . "$SANDBOX/qwen.env"; set +a
if ! curl -sf -o /dev/null -H "Authorization: Bearer $OPENAI_API_KEY" "$OPENAI_BASE_URL/models"; then
  if grep -qE '^Host[[:space:]]+llm-tunnel([[:space:]]|$)' "$HOME/.ssh/config" 2>/dev/null; then
    ssh -fN -o ServerAliveInterval=30 -o ServerAliveCountMax=4 -o ExitOnForwardFailure=yes llm-tunnel
    sleep 2
  fi
  curl -sf -o /dev/null -H "Authorization: Bearer $OPENAI_API_KEY" "$OPENAI_BASE_URL/models" \
    || { echo "Model not reachable at $OPENAI_BASE_URL"; exit 1; }
fi

mkdir -p "$WORK/logs"
SETTINGS="$WORK/logs/$TASK-settings.json"
sed -E "s/(\"contextWindowSize\": *)[0-9]+/\1$CONTEXT/" "$SANDBOX/settings.json" > "$SETTINGS"

# Prefix template (D-43). A run holds its slot for its whole life (the lock goes when this script exits), and
# id_slot sends all its requests there: left alone, the server would pick the idle slot with the longest common
# prefix, which is another agent between turns, not the template. If no slot or template, the run is cold.
SLOT=""
mkdir -p "$WORK/slots"
for n in 0 1 2 3; do
  exec 9>"$WORK/slots/$n.lock"
  if flock -n 9; then SLOT=$n; break; fi
  exec 9>&-
done
[ -z "$SLOT" ] || "$REPO/tools/local-agent/prefix_template.py" pin "$SETTINGS" "$SLOT"
rm -rf "$TASKDIR"
git clone --no-hardlinks --quiet "$REPO" "$TASKDIR"

# New task: branch from main. Feedback round: continue the earlier branch, then merge main (new feedback).
if git -C "$REPO" rev-parse -q --verify "local/$TASK" >/dev/null; then
  git -C "$TASKDIR" fetch -q "$REPO" "local/$TASK:local/$TASK"
  git -C "$TASKDIR" checkout -q "local/$TASK"
  git -C "$TASKDIR" merge -q --no-edit origin/main
else
  git -C "$TASKDIR" checkout -q -b "local/$TASK"
fi

RESTORED=0
FIRST="$LOG.first"
WATCH=""
if [ -n "$SLOT" ]; then
  # Finished sessions stay in the shared pool (--no-cache-idle-slots), and a full pool refuses a restore.
  "$REPO/tools/local-agent/prefix_template.py" free "$SLOT" 9>&- || true
  "$REPO/tools/local-agent/prefix_template.py" free 9>&- || true
  if "$REPO/tools/local-agent/prefix_template.py" restore "$SLOT"; then RESTORED=1; fi
  "$REPO/tools/local-agent/prefix_template.py" watch "$SLOT" "$FIRST" "$RESTORED" 9>&- &
  WATCH=$!
fi

# -o stream-json writes events as they happen, so a run stopped by the timeout still leaves a log.
start=$(date +%s)
set +e
# -k: Qwen Code sometimes ignores the TERM (T-012 round 2 ran 20 minutes past it), so KILL the
# docker client after a 2-minute grace period. Killing the client does not stop the container, so it
# is named and force-removed below.
CONTAINER="cad-agent-$TASK-$$"
timeout -k 120 "$TIMEOUT" docker run --rm --name "$CONTAINER" \
  --env-file "$SANDBOX/qwen.env" \
  -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
  -v "$SETTINGS:/home/ubuntu/.qwen/settings.json:ro" \
  -v "$TASKDIR:/work" \
  --network host \
  qwen-agent -o stream-json --yolo -p "Read QWEN.md. Then complete tasks/$TASK.md. If it has a Feedback section, address the newest feedback first. Build and run all tests before you stop." \
  > "$LOG" 2>&1 9>&-
rc=$?
docker rm -f "$CONTAINER" >/dev/null 2>&1 || true
[ -z "$WATCH" ] || { kill "$WATCH" 2>/dev/null; wait "$WATCH" 2>/dev/null; }
[ -z "$SLOT" ] || "$REPO/tools/local-agent/prefix_template.py" free "$SLOT" 9>&-
set -e
secs=$(( $(date +%s) - start ))

# template_reused: the first request continued from the template. first_prompt_tokens: what it processed.
REUSED=0; PROCESSED=""
[ ! -s "$FIRST" ] || read -r REUSED PROCESSED < "$FIRST"
echo "$TASK,$(date -Iseconds),$secs,$rc,$REUSED,$PROCESSED" >> "$REPO/metrics/runs.csv"
git -C "$TASKDIR" add -A
git -C "$TASKDIR" commit -qm "local agent: $TASK" || true
git -C "$REPO" fetch -q "$TASKDIR" "+local/$TASK:local/$TASK"
# The branch is in the repo now; the clone's build (about 600 MB) is not needed again, and 68 of them once
# filled the disk in another project (2026-11-04). Review builds the branch elsewhere.
rm -rf "$TASKDIR/build"

echo "Exit code $rc (124 = timeout), $secs s. Log: $LOG"
echo "Slot ${SLOT:-none}, template reused $REUSED, first request processed ${PROCESSED:-unknown} tokens"
echo "Review: git diff main...local/$TASK"
