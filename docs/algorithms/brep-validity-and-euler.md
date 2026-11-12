# B-rep validity checks and Euler operators

Design note for `cad/topo` (M3). The data layout and handle rules are decided in
docs/decisions/D-009-brep-layout-and-handles.md; read that first. This note fixes what "valid"
means and what each Euler operator does, exactly enough that tests can be written from it.

References: M. Mäntylä, *An Introduction to Solid Modeling* (1988), ch. 9–11 (Euler operators,
half-edge structure); I. Stroud, *Boundary Representation Modelling Techniques* (2006), ch. 3–4;
the Parasolid documentation on fins (our coedges) and ring loops.

## Terms
- `start(c)` of a coedge: `edge.v0` if `c.reversed` is false, else `edge.v1`. `end(c)` the other one.
- A loop's *ring* is its coedges in `next` order, starting at `loop.first`.
- Counts per shell: V vertices, E edges, F faces, L loops, H = L − F (holes, when every face has
  at least one loop), G genus.

## Validity

The checker returns a list of defects `{code, entity kind, index}`, in a fixed order: by check, then
by entity kind (vertex, edge, coedge, loop, face, shell, lump, body), then by index, each triple at
most once. Dead entities are not checked. A valid body gives an empty list. It never crashes on a
broken body: T1 range-checks every handle, and the later checks run only when T1 found nothing, so
they can follow handles freely; every walk is bounded by the size of the array it walks.

### Topological checks (no geometry)
| Code | Rule |
|---|---|
| T1 handle | every handle stored in a live entity (and the body's `first_lump`) is in range and refers to a live entity, or is the invalid handle where the layout allows it: list links (`next` of a loop, face, shell, lump), a face's `first_loop` (a full sphere has none), the body's `first_lump` (an empty body); a loop has exactly one of `first` and `vertex` |
| T2 ring | for each coedge c: `c.next.prev == c`, `c.prev.next == c`, `c.next.loop == c.loop`; walking `next` from `loop.first` returns to it within the coedge count and visits every coedge whose `loop` is that loop |
| T3 chain | `end(c) == start(c.next)` for every coedge |
| T4 partner | `c.partner != c`, `c.partner.partner == c`, `c.partner.edge == c.edge`, `c.partner.reversed != c.reversed`; `edge.coedge` is one of the edge's two coedges and its `edge` is that edge |
| T5 manifold | every live edge is used by exactly two live coedges |
| T6 owner | every loop listed by a face has `face` equal to that face, every face listed by a shell has `shell` equal to it, every shell listed by a lump has `lump` equal to it; every live loop, face, shell and lump is listed exactly once (lumps by the body's `first_lump` list) |
| T7 connected | the faces of a shell are connected through partners, and a coedge's partner lies in a face of the same shell |
| T8 Euler | per shell, V − E + 2F − L = 2(1 − G) for some integer G ≥ 0: the value is even and at most 2. Skipped for a shell with a face that has no loops (a full sphere or torus) or with a torus face, where faces need not be disks with holes |

### Geometric checks (per-entity tolerances, D-009)
| Code | Rule |
|---|---|
| G1 range | every edge has `t0 < t1`, both finite; a closed edge (`v0 == v1`) on a circle or ellipse spans the whole curve (see below) |
| G2 ends | the curve point at `t0` is within `max(edge.tol, v0.tol)` of `v0`, likewise `t1` and `v1` |
| G3 on face | sampled points of each edge's curve are within `edge.tol` of the surface of each of its two faces |
| G4 kinds | every surface and curve reference has a known kind and an index in range |

G1's closed-edge rule is stated in parameter terms: a closed circle or ellipse edge has
`t1 = t0 + 2π` as stored: the operation that makes it writes `t1 = t0 + kTwoPi` (one fixed
constant), and the check recomputes `t0 + kTwoPi` and requires the same bits. No tolerance is
involved because no measurement is: both sides are the same rounded sum. G3's sample
count and placement are fixed (they are part of the result's reproducibility).

Not checked in M3: loop orientation on curved faces, face self-intersection, faces crossing each
other. These need point-in-face classification and surface–surface intersection (M5).

## Euler operators

Each operator edits a body under construction (D-009: append new entities, mark killed ones dead,
never reuse). Topology only: new faces get the surface of the face they were split from, new edges
get no curve (`kind none`) and new vertices the point the caller gives; the caller assigns geometry
afterwards. Each operator states its preconditions; it checks them and returns a failure value
instead of editing when one does not hold.

Count changes (ΔV, ΔE, ΔF, ΔL, ΔS, ΔG) keep V − E + 2F − L − 2S + 2G = 0, so a valid body stays
valid topologically.

| Operator | Δ V E F L S G | What it does |
|---|---|---|
| `mvfs(p)` | +1 0 +1 +1 +1 0 | new lump, shell, face, and an isolated-vertex loop at a new vertex at `p` |
| `mev(loop, after, p)` | +1 +1 0 0 0 0 | new vertex at `p` and a spur edge to it from `end(after)` (or from the loop's isolated vertex when `after` is invalid): coedges `c1` (forward, out) and `c2` (reversed, back) inserted after `after` |
| `mef(loop, a, b)` | 0 +1 +1 +1 0 0 | new edge from `end(a)` to `end(b)`, splitting the loop and its face in two (details below) |
| `kemr(c)` | 0 −1 0 +1 0 0 | kill the edge of `c`, whose two coedges lie in the same loop, splitting that loop into two loops of the same face |
| `kfmrh(keep, kill)` | 0 0 −1 0 0 +1 | kill face `kill`, which has exactly one loop and lies in the same shell as `keep`; that loop becomes a loop (a hole) of `keep` |
| `semv(e, p)` | +1 +1 0 0 0 0 | split edge `e` at a new vertex at `p`: `e` keeps `v0` to the new vertex, a new edge runs on to the old `v1`; each coedge of `e` gets a neighbour coedge for the new edge, in loop order |

Their inverses (`kvfs`, `kev`, `kef`, `mekr`, `mfkrh`, `jekv`) are in `cad/topo/euler_inverse.hpp` (T-079 to T-094).

### mef in detail
`a` and `b` are coedges of `loop` (they may be the same coedge), or both invalid when `loop` is an
isolated-vertex loop. A new edge `e` runs from `end(a)` to `end(b)` (`v0 = end(a)`, `v1 = end(b)`).
Two coedges: `n1` (forward) after `a`, followed by the old `b.next`; `n2` (reversed) after `b`,
followed by the old `a.next`.
- `loop` keeps the ring through `n1`: `a, n1, old b.next, ..., ` back to `a`.
- A new loop in a new face takes the ring through `n2`: `old a.next, ..., b, n2`.
- When `a == b`, `e` is closed (`v0 == v1`): `loop` gets `a, n1, old a.next, ...` and the new loop is
  `n2` alone.
- From an isolated-vertex loop at vertex `v`: `e` is closed at `v`, `loop` becomes `n1` alone and the
  new loop `n2` alone; the loop no longer holds a vertex.
- The new face copies the old face's surface reference and sense, and joins the same shell after the
  old face.

### kemr in detail
`c` and its partner `p` must be in the same loop. Remove both and the edge. `loop` keeps the ring
`c.next ... p.prev`; a new loop of the same face takes `p.next ... c.prev`. If a part is empty
(`c.next == p`, a spur), that loop becomes an isolated-vertex loop at `end(c)`; likewise for the other
part at `end(p)`.

### Worked example: a cylinder without seams
`mvfs` (V1 F1 L1, isolated `v`) → `mef(L1)` closed circle `e1` at `v` (E1 F2 L2) → `mev(L1, n1, p2)`
spur to `v2` (V2 E2) → `mef(L1, c1, c1)` closed circle `e3` at `v2` (E3 F3 L3) → `kemr(c1)` removes
the spur (E2 L4). Result: V2 E2 F3 L4, V − E + 2F − L = 2 − 2 + 6 − 4 = 2, G = 0: the side face has
two loops of one coedge each, top and bottom one each.

## Testing
- Fixtures (tests/unit/topo): a hand-built tetrahedron, cube, and the cylinder above, each checked
  valid, and each with planted defects (a broken `next`, a wrong partner, a missing face listing, a
  vertex moved off its edge) that the checker must report with the right code and entity.
- Every Euler operator: counts change by the table, the checker passes after each step of a sequence,
  and preconditions that fail leave the body unchanged.
