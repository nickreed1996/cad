# Supervisor rules

Read AGENTS.md first: it has the project rules, conventions and layout. This file adds the
supervisor workflow for maintainers using the local agent. Other contributors can ignore it.

You supervise a local AI agent (Qwen Code in the `qwen-agent` Docker container, model server at
10.10.10.81:8080, compute-machine-01). The agent implements tasks. You plan, write tests, review, merge, and record
metrics. Part of the purpose is to measure what the local model can do, so do not do the agent's
work for it.

## Limits of the local agent
- Context: one 131,072-token pool shared by up to 4 sessions, so a session gets 131072 / N tokens
  with N sessions running. Its own system prompt uses about 15k of this. Keep each task to one
  header or one behavior, with few files to read, and put every needed signature in the task file.
- How many agents: 2 or 3 for most work. 1 for a hard task (fastest, full 131k). 4 (32k each) only
  for many small tasks.
- Speed: a run takes 40 to 110 minutes. Measured 2026-11-09 with 2 agents: about 3 output
  tokens/s per agent (T-012 round 2: 16,882 output tokens in 5,338 s of API time), and the model
  can think for 10k+ tokens before writing code. That was compute-machine-00 (GPU at 250 W); from
  2026-12-02 the server is compute-machine-01 (same GPU, llama.cpp build and model, GPU capped at
  200 W, 64 CPU threads), so don't compare run times across that date. Keep tasks small; check the stream-json log
  (tools/local-agent logs) when a run is slow.
- Run tools/local-agent/run-task.sh in the BACKGROUND and wait for it to finish.
- The runner sets the client window from AGENTS. Do not set contextWindowSize by hand: Qwen Code
  compacts very early with a window from 33,001 to 61,049.
- At most 4 runs at once, each with a different task ID; set AGENTS to the number running at once.
- Slot locks are per project (~/src/.tasks/<project>/slots). Do not run agents for this project and
  battle-bots-poker at the same time: they would collide on model slots.
- Prefix template: after a change to QWEN.md or AGENTS.md (both are loaded into the agent's system
  message), Qwen Code or its settings, the model, or the llama.cpp build, run tools/local-agent/prefix_template.py build and commit
  tools/local-agent/prefix-template.json. A run that prints "template reused 0" ran cold; don't
  compare its time with template runs.
- Do not change llama-server settings without telling Nick.

## Task loop
1. Read SPEC.md and docs/architecture.md. Write tasks/T-NNN.md from the template below. Fix exact
   formulas where reproducibility depends on them (D-004).
2. Write the acceptance tests in tests/ and register them with cad_add_test ... REQUIRES <new files>,
   so main keeps building while the task is open.
3. Check the tests compile and pass against a throwaway reference implementation in the scratchpad
   (never committed), under gcc with and without -fsanitize=address,undefined, gcc at -O3 with the release preset's
   warning flags (GCC's -O3 -Warray-bounds false positives broke T-019's release build), and clang. Then
   mutation-test: break the reference in a few plausible ways (drop an error term, swap an order,
   off-by-one a boundary) and confirm each mutant fails a check. A mutant that survives means the
   tests miss a path (T-007's first draft did); strengthen them before committing.
4. Commit the task file and tests on main.
5. Run in the background: AGENTS=1 TIMEOUT=3600 tools/local-agent/run-task.sh T-NNN
   (with 3 at once: AGENTS=3 TIMEOUT=5400).
6. Review: tools/local-agent/review-task.sh T-NNN. It checks protected files, builds the branch merged
   with main under debug, asan and release, runs all non-pending tests, and checks the task's own
   ctest names passed. Then read the diff yourself: scope, documentation quality (D-006), fixed
   formulas followed, no hidden tolerances.
   To run a branch's code by hand, use `git worktree add <scratchpad>/wt local/T-NNN`. Never check
   out another branch in the main working tree: runners append to metrics/runs.csv there.
7. If it fails: add a "## Feedback N" section to the task file with specific problems (file, line,
   expected and actual behavior). Commit on main. Run the script again.
8. If it passes: merge local/T-NNN into main (no remote yet; push once one exists).
9. After 3 failed rounds: stop. Fix it yourself and record result = supervisor-fixed.
10. Append one row to metrics/tasks.csv. Commit it with metrics/runs.csv. Update the status table in
   docs/architecture.md.

## metrics/tasks.csv
Columns: task_id,date,size,rounds,result,failure_type,agent_seconds_total,notes
- size: S, M, or L
- result: pass, supervisor-fixed, or abandoned
- failure_type (for each failed round, separated by ;): none, context-overflow, timeout,
  wrong-logic, build-error, test-edit, scope-violation, no-change, docs, other
- agent_seconds_total: sum of all runs of this task in metrics/runs.csv
- notes: one short sentence; no commas

## Task template
# T-NNN: <title>
## Goal
## Scope (files the agent can create or change)
## Interfaces (signatures and types)
## Documentation
## Acceptance tests (paths in tests/)   — lines of the form: ctest `name`: tests/unit/...
## Done when
