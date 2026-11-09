# D-005: Strict testing — own harness, sanitizers, tests first
Status: Accepted
Date: 2026-11-08

## Context
A geometry kernel fails in subtle ways: rounding, degenerate inputs, memory errors in hand-tuned code,
data races in parallel code. The owner asked for a very strict test environment. D-001 rules out
GoogleTest, Catch2 and similar.

## Decision
- **Own harness** (`tests/harness/cad_test.hpp`): `CAD_TEST`, `CAD_CHECK`, `CAD_REQUIRE`,
  `CAD_CHECK_NEAR` (explicit tolerance), `CAD_CHECK_EXACT` (same bits), and a deterministic RNG
  (`cad_test::Rng`, SplitMix64). Each test file is its own executable, registered with ctest through
  `cad_add_test`, with a 120 s timeout. A test binary with no cases fails.
- **Warnings are errors** with a large set: `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion
  -Wshadow -Wdouble-promotion -Wold-style-cast -Wnull-dereference -Wformat=2 -Wcast-qual -Wundef` and
  more; library code adds `-Wfloat-equal`.
- **Header self-containment**: every library header is compiled on its own with the library warning
  set, so header-only code is checked even before anything includes it.
- **Presets**: `debug`, `release`, `native`, `asan` (address + undefined behaviour, no recovery),
  `tsan`. Merging requires clean debug, asan and release builds and test runs; tsan as well once
  threads exist.
- **Policy test** (`policy_sources`): dependencies, layering and file documentation (D-001, D-006).
- **Tests first, written by someone else.** Acceptance tests are written before the implementation,
  checked against a throwaway reference, and the implementer may not change them. A task's tests are
  registered with `REQUIRES <files>` so main keeps building; until those files exist the test is a
  failing placeholder labelled `pending`.
- **Deterministic tests**: fixed seeds, no wall-clock dependence, no sleeps, no reliance on thread
  timing.
- **Tolerances are justified**: each `CAD_CHECK_NEAR` carries a comment explaining its tolerance.

Planned (with their own tasks):
- `bench/` with our own micro-benchmark harness; baselines recorded per machine; a regression beyond a
  threshold fails the benchmark check (run separately from ctest).
- Golden files for generative names and semantic diffs (SPEC §3, §7).
- A mutation fuzzer for the part-file parser, written here.

## Alternatives
- *GoogleTest / Catch2 / doctest*: mature, but third-party (D-001).
- *One big test binary*: faster to link, but a crash takes down every case and sanitizer reports are
  harder to attribute.

## Consequences
- The harness is deliberately small; features are added only when tests need them.
- ThreadSanitizer fails at startup on Linux 6.x kernels with wide address randomization; the `tsan`
  preset runs each test under `setarch <arch> -R` (randomization off for that process only).
- Clang's sanitizer runtime is not installed on every machine (it isn't on the main dev box), so the
  sanitizer presets are exercised with gcc there.
