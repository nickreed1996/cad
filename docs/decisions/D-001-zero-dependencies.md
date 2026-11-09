# D-001: Zero third-party dependencies
Status: Accepted
Date: 2026-11-08

## Context
The project owner wants every part of the backend written here: the geometry kernel, solvers,
parsers, file formats, and test tooling. Three reasons:
- **Performance control.** Every hot path can be shaped for this system's data and threading, with no
  library boundary or foreign data model in the way.
- **Modifiability.** Anyone who downloads the project can hand it to their own AI and change anything.
  Every line that matters is in the repository, documented, and built the same way.
- **Simplicity of building and licensing.** Only a compiler and CMake are needed; no license terms of
  other projects come along.

An earlier draft of SPEC.md chose OpenCASCADE as the geometry kernel. This decision replaces that.

## Decision
Shipped code (everything under `src/`, `include/`, `tests/`, `bench/`) uses only:
- the C++20 standard library, and the C11 standard library for the C API;
- `find_package(Threads)`, which is the platform's thread support, not a third-party package.

Not allowed: third-party libraries, vendored or copied code, git submodules, package managers
(vcpkg, Conan), FetchContent/ExternalProject, code generators that must be installed separately.

Within the standard library, `<execution>` is banned: libstdc++ implements the parallel algorithms
on Intel TBB, so using them silently adds a third-party dependency. Parallelism goes through our own
job system (D-004).

Operating-system headers (POSIX, Win32) and compiler intrinsics (`<immintrin.h>`) are not third-party
but are platform-specific. They are not allowed yet; when a real need appears (memory mapping,
thread affinity, explicit SIMD), a decision record will allow them in one isolated place
(`src/cad/core/platform/`).

**Build tools are not dependencies.** A C++20 compiler, CMake ≥ 3.21 and Ninja (or another CMake
generator) are required to build. Optional maintainer tooling under `tools/` (the local-agent
workflow uses bash, Python and Docker) is never needed to build or test.

## Alternatives
- *Use OpenCASCADE for geometry*: saves years on the kernel, but brings a large LGPL C++ codebase with
  its own data model, threading assumptions and naming system, and makes native generative naming
  (SPEC §3) a retrofit. Rejected by the owner.
- *Allow a few small header-only libraries* (a test framework, a formatter): convenient, but each one
  is a line we didn't write and can't fully reshape, and the rule becomes a judgement call. A clean
  rule is easier to keep.

## Consequences
- We write the B-rep kernel, intersections, booleans, fillets, the 2D constraint solver, sparse
  linear algebra, robust predicates, STEP/STL/3MF I/O, a test harness and a benchmark harness. This is
  the main cost of the project and is accepted.
- No `std::execution::par`; we own the thread pool and its determinism guarantees.

## Enforcement
`tests/policy/check_sources.cmake` (ctest `policy_sources`) rejects non-standard system includes,
`<execution>`, package use in CMake files, vendored directories and `.gitmodules`.
