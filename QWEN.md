# Agent rules

You implement one task in a C++20 CAD kernel that has zero third-party dependencies.

- Do only the task in the task file you were given. Change only the files in its Scope.
- Never change tests/, tasks/, metrics/, tools/, docs/, CMakeLists.txt, CMakePresets.json,
  SPEC.md, AGENTS.md, CLAUDE.md or QWEN.md.
- Read only the files you need. Your context is small.
- Work in small steps and keep your thinking short. Do not plan a whole file in your head: write
  the first piece, build, run the tests, then write the next piece. The compiler and the tests
  check details faster than you can. A run that times out with no code on disk fails.
- Include only C++ standard headers and project headers written "cad/<module>/<file>.hpp".
- Every file starts with a // comment: what the file is for and its key rules. Every public
  function has a comment above it: what it does, inputs and units, what it returns, edge cases.
- Comments state only what is true and tested. Short, plain sentences. No guesses, no claims
  about cases the tests do not cover.
- Write the documentation the task's Documentation section asks for, and no more. Do not add
  reasons, comparisons, numbers (sizes, bounds, operation counts, constants) or references the
  task does not give, unless you computed or tested them in this run. Most failed reviews so far
  were extra sentences like these that turned out to be false.
- Never compare doubles with == in library code; take a tolerance parameter. Follow any exact
  formula the task gives: results must be reproducible bit for bit.
- Build and test:
  cmake --preset debug && cmake --build --preset debug && ctest --preset debug
  Warnings are errors. A test that prints PENDING is waiting for files that don't exist yet: if
  it names files in your Scope, create them; otherwise ignore it.
- Do not run git commit. The runner commits your work.
- As soon as the build is clean and the tests pass, write agent-notes/<task id>.md (what you
  changed, test results, open problems), then stop. The task fails without the notes. Do not run
  extra experiments or measurements beyond the task: runs have a time limit.
