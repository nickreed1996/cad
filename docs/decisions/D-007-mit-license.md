# D-007: MIT license
Status: Accepted
Date: 2026-11-08

## Context
The owner wants the project completely free and open source, and never intends to make money from
it. Others may use it commercially; that is fine. Anyone should be able to download it, change it,
and redistribute it without asking.

## Decision
The project is released under the **MIT License** (`LICENSE`). The copyright line names "The CAD suite
contributors", so every contributor is covered without listing individuals.

## Alternatives
- *Apache-2.0*: also permissive, and adds an explicit patent grant. Rejected only for simplicity: MIT
  is one paragraph that anyone, or any AI, can read and understand at once, and it is the most widely
  compatible permissive license.
- *GPL / LGPL / MPL (copyleft)*: would force derivatives to stay open. The owner explicitly allows
  others to build closed or commercial products on it, so copyleft would go against that intent.
- *Public domain (CC0 / Unlicense)*: maximally free, but public-domain dedication is not recognized
  the same way in every country; MIT gives the same practical freedom with clearer legal standing.

## Consequences
- Anyone may use, modify, sell or close-source derivatives, keeping only the copyright and license
  notice.
- Contributions are accepted under the same license (inbound = outbound).
