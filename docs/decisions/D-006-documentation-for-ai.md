# D-006: Documentation written for the next AI or person
Status: Accepted
Date: 2026-11-08

## Context
The owner intends to publish the project so that anyone, anywhere, can download it, give it to their
own AI, and start modifying it. That AI arrives with no memory of how the project was built. It needs
to find, in the repository alone, what each part does, why it was designed that way, and what must
not be broken.

## Decision
1. **One entry point**: `AGENTS.md`, tool-neutral, giving the rules, reading order and conventions.
   `README.md` points to it. Tool-specific files (`CLAUDE.md`, `QWEN.md`) only add workflow.
2. **Every source file starts with a `//` comment** saying what the file is for, its key invariants,
   and references (SPEC section, decision records, papers). Enforced by `policy_sources`.
3. **Every public function has a contract comment**: what it computes; inputs with units and valid
   ranges; outputs and failure cases; tolerance meaning; complexity when not obvious; thread safety;
   any fixed formula that reproducibility depends on. Checked in review.
4. **Decision records** (`docs/decisions/D-NNN-*.md`) for every choice with reasonable alternatives,
   including the alternatives and why they lost. Never rewritten; superseded by newer records.
5. **Algorithm notes** (`docs/algorithms/`) before implementing anything non-trivial: approach,
   alternatives, numerical robustness, references.
6. **Build history in the repository**: task specs with review feedback (`tasks/`), implementer
   notes (`agent-notes/`) and metrics (`metrics/`) are committed, so the path from requirement to
   code is visible.
7. **Plain language.** Short sentences, terms defined in SPEC's glossary, no unexplained
   abbreviations, no references to private conversations ("as discussed").

## Alternatives
- *Generated API docs only (Doxygen-style)*: describes what, not why, and Doxygen is a third-party
  tool. Comment syntax stays plain `//` so any tool can read it.
- *External wiki*: drifts from the code and isn't in the download. Rejected.

## Consequences
- More writing per change. Accepted: documentation is part of the deliverable, not an extra.
- Review checks documentation as strictly as code; "docs" is a recorded failure type in
  `metrics/tasks.csv`.
