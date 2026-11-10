# AGENTS.md — guide for AI systems and human contributors

Start here. This file tells any AI (or person) what this project is, the rules that are never broken,
and where to find the reasons behind them. It is deliberately tool-neutral: it works for Claude,
Qwen, GPT, Gemini, or a person reading on their own.

## What this is
A 3D mechanical CAD suite whose files are human-readable recipes, whose version control works on
named entities instead of text lines, and whose features carry manufacturing intent. See `SPEC.md`.

The backend (geometry kernel, solvers, language, diff/merge, file I/O) is written from scratch in
C++20, with a C API at the boundary, and **zero third-party dependencies**. There is no front end yet.

Status: pre-alpha foundations. Nothing is usable as a CAD tool yet.

## Read in this order
1. `AGENTS.md` (this file): rules and workflow.
2. `SPEC.md`: what the product does and why. Sections 0, 3, 7 and 8 are the core.
3. `docs/architecture.md`: modules, the layer order, data flow, current status.
4. `docs/decisions/`: one file per decision (`D-NNN-*.md`), with the alternatives and the reason.
   Read a decision before changing anything it covers.
5. The code. Every file starts with a comment saying what it is for.

## Rules that are never broken
1. **No third-party code** (D-001). Only the C++20 and C11 standard libraries. No package managers,
   submodules, vendored code or `find_package` (except `Threads`). `<execution>` is banned because
   libstdc++ needs Intel TBB for it. The `policy_sources` test enforces this.
2. **Layer order** (docs/architecture.md). A module includes only lower-ranked modules. Enforced by
   `policy_sources`.
3. **Reproducible results** (D-004). Same input, same build: bit-identical output, regardless of
   thread count or scheduling. No `-ffast-math`, no FMA contraction, fixed formulas, fixed reduction
   order, no output ordered by pointer address or hash-table iteration.
4. **Explicit tolerances.** No hidden global epsilon. Every geometric comparison takes its tolerance
   as a parameter. Library code never compares doubles with `==` (`-Wfloat-equal` is an error).
5. **Warnings are errors**, on gcc and clang, with a large warning set (D-005).
6. **Tests come first and are not edited to pass.** Acceptance tests are written before the code,
   and the implementer does not change them. If a test is wrong, say so; don't change it.
7. **Everything is documented** (D-006). File header comment, a contract comment on every public
   function, a decision record for every real choice.

## Build and test
Needs only a C++20 compiler (gcc ≥ 12 or clang ≥ 16), CMake ≥ 3.21 and Ninja.
```sh
cmake --preset debug && cmake --build --preset debug && ctest --preset debug
```
Presets: `debug`, `release`, `native` (`-march=native`), `asan` (AddressSanitizer +
UndefinedBehaviorSanitizer), `tsan` (ThreadSanitizer). Before merging, debug, asan and release must
all be clean; tsan too once the code has threads.

Tests labelled `pending` are placeholders for files a task hasn't created yet. `ctest -LE pending`
skips them.

## Layout
```
SPEC.md                 product specification
docs/architecture.md    modules, layer ranks, data flow, status
docs/decisions/         D-NNN decision records
src/cad/<module>/       library code, namespace cad::<module>
tests/harness/          the project's own test harness (cad_test.hpp)
tests/unit/<module>/    unit tests, one executable per file
tests/policy/           repository policy checks (dependencies, layering, docs)
tasks/                  task specs (T-NNN.md), including review feedback
agent-notes/            implementer notes per task
metrics/                time and rounds per task (local-agent workflow)
tools/local-agent/      optional maintainer tooling for the local-agent workflow (not needed to build)
```

## Code conventions
- Namespaces `cad::<module>`; types `PascalCase`; functions and variables `snake_case`; constants
  `kPascalCase`; files `snake_case.hpp/.cpp`; one main concept per header.
- Project includes are written `"cad/<module>/<file>.hpp"`.
- Geometry values are plain, trivially copyable structs of `double`. Large collections are stored as
  contiguous arrays and referenced by integer handles, not pointers (D-002).
- Expected failures are returned as values (`std::optional`, result structs), not thrown. Library code
  does not throw for control flow; running out of memory terminates.
- No RTTI-based dispatch (`dynamic_cast`) and no virtual calls in hot paths.
- Parallel code uses the core job system (planned) and follows D-004.

### Documentation standard
- **File header**: what the file is for, its key invariants, and references (SPEC section, decision
  records, papers or books for algorithms).
- **Public function**: what it computes; inputs, with units and valid ranges; what it returns,
  including failure cases; tolerance meaning; complexity if not obvious; thread safety; any fixed
  formula that reproducibility depends on.
- **Non-trivial algorithms** get a note in `docs/algorithms/` before implementation: the approach, the
  alternatives considered, numerical-robustness concerns and references.
- **Decisions**: when a choice has reasonable alternatives, add `docs/decisions/D-NNN-short-name.md`
  (template in `docs/decisions/README.md`). Accepted decisions are not rewritten; a later decision
  supersedes them.
- **Commit messages** say what changed and why, and cite T-/D- numbers.
- **Every claim in a comment must be true of the code below it.** The two that review most often
  finds wrong (T-036 to T-050):
  - *NaN*: say which inputs a NaN can reach and what each gives. Trace each input through the
    formula: an input that never reaches the tested value (a frame axis that is only copied into the
    result, a tolerance compared with `!(x > tol)`) does not give the failure the others give. "A NaN
    in any input gives std::nullopt" is almost never true.
  - *Reproducibility*: `std::sqrt`, `std::fabs`, `+ - * /` and `std::fma` are exact or correctly
    rounded, so results built only from them are bit-identical in every build. `std::sin`, `std::cos`,
    `std::atan2`, `std::acos` and the like are not: anything that uses them, even through a constant
    such as the sine of an angle stored in a struct, agrees only within a tolerance (D-004).

## Making a change (any contributor, any AI)
1. Read the relevant SPEC section, the architecture entry for the module, and its decision records.
2. If the change needs a new design choice, write the decision record first.
3. Write or extend the tests first. Register them in `tests/CMakeLists.txt` with `cad_add_test`.
4. Implement. Keep to one module where you can.
5. Build and test under debug, asan and release. All warnings fixed, `policy_sources` passing.
6. Update docs: file headers, function contracts, `docs/architecture.md` status table.

## The local-agent workflow (maintainers)
This project is built partly by a local model (Qwen Code) supervised by Claude: the supervisor writes
task specs and tests, the agent implements, the supervisor reviews and merges. `CLAUDE.md` holds the
supervisor rules, `QWEN.md` the agent rules. The `tasks/`, `agent-notes/` and `metrics/` folders
record what was asked, what was built, and how review went. You don't need any of this to contribute;
it's kept so the project's history is fully visible.
