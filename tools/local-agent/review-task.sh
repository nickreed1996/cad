#!/usr/bin/env bash
# Usage: tools/local-agent/review-task.sh T-001 [preset ...]
# Supervisor review of local/T-NNN: protected-file check, changed files, then for each preset
# (default: debug asan release) a clean build of the branch merged with main and a full test run.
# Also checks that the task's own ctest names (lines "ctest `name`" in the task file) ran and
# passed, and prints the agent notes. Exit 0 only if every check passes.
set -uo pipefail
TASK="$1"; shift
PRESETS=("$@"); [ ${#PRESETS[@]} -eq 0 ] && PRESETS=(debug asan release)
REPO="$(git rev-parse --show-toplevel)"
BR="local/$TASK"
WT="$HOME/src/.tasks/$(basename "$REPO")/review-$TASK"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
fail=0

echo "== Changed files"
git -C "$REPO" diff --stat main..."$BR"

echo "== Protected files (must be empty)"
prot="$(git -C "$REPO" diff --stat main..."$BR" -- tests/ tasks/ metrics/ tools/ docs/ \
  CMakeLists.txt CMakePresets.json SPEC.md AGENTS.md CLAUDE.md QWEN.md)"
if [ -n "$prot" ]; then echo "$prot"; echo "PROTECTED FILES CHANGED"; fail=1; else echo "(none)"; fi

git -C "$REPO" worktree remove --force "$WT" 2>/dev/null; rm -rf "$WT"
git -C "$REPO" worktree add -q --detach "$WT" "$BR"
if ! git -C "$WT" merge -q --no-edit main >/dev/null 2>&1; then
  echo "MERGE CONFLICT with main"; fail=1
else
  names="$(grep -oE 'ctest `[a-z0-9_]+`' "$REPO/tasks/$TASK.md" | sed -E 's/ctest `(.*)`/\1/' | sort -u)"
  for p in "${PRESETS[@]}"; do
    echo "== Preset $p"
    if ! (cd "$WT" && cmake --preset "$p" >/dev/null 2>"$WT/cmake-$p.err"); then
      cat "$WT/cmake-$p.err"; echo "CONFIGURE FAILED ($p)"; fail=1; continue
    fi
    out="$(cd "$WT" && cmake --build --preset "$p" 2>&1)"; rc=$?
    warn="$(echo "$out" | grep -iE 'warning:|error:' | head -40)"
    [ -n "$warn" ] && echo "$warn"
    if [ $rc -ne 0 ]; then echo "BUILD FAILED ($p)"; fail=1; continue; fi
    [ -n "$warn" ] && { echo "BUILD HAS WARNINGS ($p)"; fail=1; }
    # Placeholders for other tasks' unfinished files are labelled pending; skip them.
    tout="$(cd "$WT" && ctest --preset "$p" -LE pending --timeout 300 2>&1)" || fail=1
    echo "$tout" | grep -E 'Failed|tests passed|\*\*\*' | head -40
    for n in $names; do
      # A here-string, not a pipe: with pipefail, grep -q quitting early can SIGPIPE echo (T-402).
      if grep -qE "Test +#[0-9]+: $n \.+ +Passed" <<<"$tout"; then echo "task test $n: passed"
      else echo "task test $n: NOT RUN OR FAILED"; fail=1; fi
    done
  done
fi
git -C "$REPO" worktree remove --force "$WT" 2>/dev/null

echo "== Agent notes"
git -C "$REPO" show "$BR:agent-notes/$TASK.md" 2>/dev/null || { echo "NO AGENT NOTES"; fail=1; }

echo "== Result: $([ $fail -eq 0 ] && echo PASS-CHECKS || echo FAIL)"
exit $fail
