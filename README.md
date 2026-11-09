# CAD suite (working title)

A 3D mechanical CAD system built around three ideas:

- **Readable files.** A part is a plain-text recipe that a person or an AI can read top to bottom
  and understand: what was made, how, and why.
- **Version control on named entities.** Every face, edge and feature has a stable name derived from
  what created it, so diffs and merges talk about `cable_slot.floor` instead of line 212.
- **Designed for manufacture.** Features are written in terms of the process that will make them
  (3-axis milling first), and the design is checked against that process.

The backend is written from scratch in C++20 with **no third-party dependencies**, including its
own geometry kernel, and is built to use every core of a modern machine while staying
bit-for-bit reproducible.

**Status:** pre-alpha. The foundations (build, test harness, policy checks, docs) are in place;
the kernel is being written.

## Build
Needs a C++20 compiler (gcc ≥ 12 or clang ≥ 16), CMake ≥ 3.21 and Ninja. Nothing else.
```sh
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

## Working on it, with or without an AI
Point your AI (or yourself) at [`AGENTS.md`](AGENTS.md). It has the rules, the reading order, and the
conventions. The specification is [`SPEC.md`](SPEC.md); the reasons behind each design choice are in
[`docs/decisions/`](docs/decisions/).

## License
Not chosen yet. Until a license is added, the code is not licensed for reuse.
