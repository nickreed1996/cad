// body.hpp — the records of every B-rep entity and the Body that owns them (M3).
//
// What a Body is. One solid model's boundary representation: every lump, shell, face, loop, coedge,
// edge and vertex in one array per kind, plus every surface and curve, in one array per kind
// (docs/decisions/D-009). An entity names another with a typed handle from cad/topo/handle.hpp —
// a 32-bit index into the right array — never with a pointer. A Body is a plain value: copying it
// copies all of its arrays, and every record is a trivially copyable aggregate, so nothing here
// needs a destructor or reference counting. Operations take a body, edit a copy, and return it;
// handles are local to one body.
//
// The entities, from the top down:
// - Lump: one connected solid region. Its shells; the first is the outer one, the rest are voids.
// - Shell: one connected closed surface. Its lump and its faces.
// - Face: a bounded piece of one surface. Its shell, a SurfaceRef, a `reversed` sense, its loops.
// - Loop: one closed boundary of a face. Its coedges, or one vertex when it has none.
// - Coedge: one use of one edge by one loop. Its edge, loop, next/prev in the loop, its partner
//   (the edge's other coedge) and a `reversed` sense.
// - Edge: a bounded piece of one curve. A CurveRef, the parameter range t0 < t1, the vertices at
//   each end, one of its two coedges, and a tolerance.
// - Vertex: a point, with a tolerance.
//
// Orientation conventions. An edge runs along its curve from t0 (its v0) to t1 (its v1); a coedge
// with `reversed` false runs the same way, and with `reversed` true it runs from edge.v1 to edge.v0.
// A face's outward normal is its surface's normal, negated when the face is `reversed`. Every loop
// runs so the face lies to its left when seen from outside, along the outward normal looking back.
// These are conventions that the validity checker and the Euler operators keep (T-056 and later);
// nothing in this header checks or maintains them. `add` stores each record exactly as given, links
// included, and `at` hands back a reference so the caller writes them.
//
// Killed entities. Nothing is removed while a body is being built: a killed entity keeps its slot
// with `alive` = false, and slots are never reused, so a handle keeps meaning the same entity for as
// long as the body exists. `compact` (later task) is what removes dead records and renumbers the
// live ones. The functions here do not test `alive`; they work on dead records the same way.
//
// Geometry. A surface or curve is stored once per body in its kind's array and shared by reference:
// a face's SurfaceRef and an edge's CurveRef are {kind, index within that kind's array}, so several
// faces can lie on one plane, or several edges on one circle. `add_surface`/`add_curve` append to
// the array of the argument's type and return the reference to use. A new kind of geometry is a new
// enumerator and a new array; reaching it is a switch on the kind, never a virtual call (D-002).
//
// Reaching a record. `at(b, h)` is unchecked: `b.<array>[h.index]`, with the precondition that h is
// valid and in range. `in_range(b, h)` is the checked test — h valid and h.index below the size of
// its array — and says nothing about whether the record is alive.
//
// Tolerances. `Body::tol` is the body's linear tolerance: the value a new vertex's or edge's `tol`
// starts at. It is stored in the record by whoever builds it; `add` does not read `b.tol`. There is
// no global epsilon: a later comparison takes the tolerance it needs as a parameter (AGENTS.md
// rule 4), and only an operation that approximates raises an entity's tolerance above the body's.
//
// Thread safety: a Body is not synchronized. Writing one (add, at through a non-const reference)
// while another thread reads or writes the same body is a data race. Readers of a finished body may
// share it: it is not changed after it is built, so concurrent const access is safe.
//
// Only <cstdint> and <vector>, cad/topo/handle.hpp, cad/math/point3.hpp and the geometry headers of
// the kinds a face or edge can lie on.
#pragma once

#include <cstdint>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/geom/torus.hpp"
#include "cad/math/point3.hpp"
#include "cad/topo/handle.hpp"

namespace cad::topo {

// Which surface a face lies on, or which curve an edge lies on. `none` means no geometry is assigned
// to that face or edge yet. The enumerators match the arrays of Body one for one.
enum class SurfaceKind : std::uint8_t { none, plane, cylinder, cone, sphere, torus };
enum class CurveKind : std::uint8_t { none, line, circle, ellipse };

// A reference to one surface (curve) of a Body: which array, and the position in it. The index
// counts within its own kind only — it is not an index into the body's surfaces as a whole. A
// default reference is `none` with the invalid index, and is never a reference to entity 0.
struct SurfaceRef {
  SurfaceKind kind = SurfaceKind::none;
  std::uint32_t index = kInvalidIndex;
};
struct CurveRef {
  CurveKind kind = CurveKind::none;
  std::uint32_t index = kInvalidIndex;
};

// A vertex: one point of the model. `tol` is how far this point may be from the curves of the edges
// that meet at it.
struct Vertex {
  cad::math::Point3 point{0.0, 0.0, 0.0};
  double tol = 0.0;
  bool alive = true;
};

// An edge: a bounded piece of one curve, between two vertices. It runs along its curve from `t0`
// (where v0 is) to `t1` (where v1 is), with t0 < t1; `coedge` is one of the two coedges that use it,
// and the other is that coedge's partner. A closed edge (a full circle) has v0 == v1 and t1 = t0 +
// 2*pi. `tol` is how far this curve may be from the surfaces of the two faces it separates.
struct Edge {
  CurveRef curve{};
  double t0 = 0.0;
  double t1 = 0.0;
  VertexId v0{};
  VertexId v1{};
  CoedgeId coedge{};
  double tol = 0.0;
  bool alive = true;
};

// A coedge: one use of one edge by one loop. `next`/`prev` chain the coedges of `loop` in the loop's
// direction; `partner` is the edge's other coedge, in the neighbouring face, running the other way,
// so the two faces that meet along an edge are one hop from it. `reversed` says whether this use
// runs against the edge's own direction: start is edge.v1 and end is edge.v0 when true.
struct Coedge {
  EdgeId edge{};
  LoopId loop{};
  CoedgeId next{};
  CoedgeId prev{};
  CoedgeId partner{};
  bool reversed = false;
  bool alive = true;
};

// A loop: one closed boundary of a face. A loop with coedges has `first` and an invalid `vertex`;
// an isolated-vertex loop (made by the first Euler operator) has a valid `vertex` and an invalid
// `first`. `next` chains the loops of one face in the order they were built.
struct Loop {
  FaceId face{};
  CoedgeId first{};
  VertexId vertex{};
  LoopId next{};
  bool alive = true;
};

// A face: a bounded piece of one surface, belonging to one shell. `reversed` negates the surface
// normal to get the outward normal. `first_loop` starts the chain of this face's loops and is
// invalid for a face with none (a full sphere). `next` chains the faces of one shell.
struct Face {
  SurfaceRef surface{};
  bool reversed = false;
  ShellId shell{};
  LoopId first_loop{};
  FaceId next{};
  bool alive = true;
};

// A shell: one connected closed surface, made of faces. `first_face` starts the chain of the
// shell's faces through their own `next`.
struct Shell {
  LumpId lump{};
  FaceId first_face{};
  ShellId next{};
  bool alive = true;
};

// A lump: one connected solid region, made of shells. `first_shell` is the outer shell; the ones
// chained after it through their own `next` are voids.
struct Lump {
  ShellId first_shell{};
  LumpId next{};
  bool alive = true;
};

// Every entity and every piece of geometry of one solid model. A plain struct: the arrays are public
// and indexed by handle, and the functions below are the usual way in. `tol` is the body's linear
// tolerance, the value new vertices and edges start with. Entity order is creation order, and so is
// the order of the `next` chains, which makes a body's contents independent of the allocator
// (docs/decisions/D-004).
struct Body {
  double tol = 0.0;
  LumpId first_lump{};
  std::vector<Lump> lumps;
  std::vector<Shell> shells;
  std::vector<Face> faces;
  std::vector<Loop> loops;
  std::vector<Coedge> coedges;
  std::vector<Edge> edges;
  std::vector<Vertex> vertices;
  std::vector<cad::geom::Plane> planes;
  std::vector<cad::geom::Cylinder> cylinders;
  std::vector<cad::geom::Cone> cones;
  std::vector<cad::geom::Sphere> spheres;
  std::vector<cad::geom::Torus> tori;
  std::vector<cad::geom::Line> lines;
  std::vector<cad::geom::Circle> circles;
  std::vector<cad::geom::Ellipse> ellipses;
};

// --- Adding entities -------------------------------------------------------------------------

// Append a record to its kind's array and return its handle: make_handle of the array's size before
// the append, so handles per kind count up from 0 and never repeat. The record is stored as given —
// `alive`, its tolerances and all its links — and nothing else in the body is touched, so the caller
// owns the links that point back. Not noexcept: a vector may allocate. An append beyond position
// kInvalidIndex yields the invalid handle (see make_handle in cad/topo/handle.hpp).
inline LumpId add(Body& b, const Lump& r) {
  const LumpId h = make_handle<LumpTag>(b.lumps.size());
  b.lumps.push_back(r);
  return h;
}
inline ShellId add(Body& b, const Shell& r) {
  const ShellId h = make_handle<ShellTag>(b.shells.size());
  b.shells.push_back(r);
  return h;
}
inline FaceId add(Body& b, const Face& r) {
  const FaceId h = make_handle<FaceTag>(b.faces.size());
  b.faces.push_back(r);
  return h;
}
inline LoopId add(Body& b, const Loop& r) {
  const LoopId h = make_handle<LoopTag>(b.loops.size());
  b.loops.push_back(r);
  return h;
}
inline CoedgeId add(Body& b, const Coedge& r) {
  const CoedgeId h = make_handle<CoedgeTag>(b.coedges.size());
  b.coedges.push_back(r);
  return h;
}
inline EdgeId add(Body& b, const Edge& r) {
  const EdgeId h = make_handle<EdgeTag>(b.edges.size());
  b.edges.push_back(r);
  return h;
}
inline VertexId add(Body& b, const Vertex& r) {
  const VertexId h = make_handle<VertexTag>(b.vertices.size());
  b.vertices.push_back(r);
  return h;
}

// Append a surface (curve) to its kind's array and return the reference for it: the kind of the
// argument and the position within that kind's array (the size before the append). The geometry is
// stored as given; nothing here checks that a frame is orthonormal or a radius is positive. Not
// noexcept: a vector may allocate.
inline SurfaceRef add_surface(Body& b, const cad::geom::Plane& s) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.planes.size());
  b.planes.push_back(s);
  return {SurfaceKind::plane, index};
}
inline SurfaceRef add_surface(Body& b, const cad::geom::Cylinder& s) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.cylinders.size());
  b.cylinders.push_back(s);
  return {SurfaceKind::cylinder, index};
}
inline SurfaceRef add_surface(Body& b, const cad::geom::Cone& s) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.cones.size());
  b.cones.push_back(s);
  return {SurfaceKind::cone, index};
}
inline SurfaceRef add_surface(Body& b, const cad::geom::Sphere& s) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.spheres.size());
  b.spheres.push_back(s);
  return {SurfaceKind::sphere, index};
}
inline SurfaceRef add_surface(Body& b, const cad::geom::Torus& s) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.tori.size());
  b.tori.push_back(s);
  return {SurfaceKind::torus, index};
}
inline CurveRef add_curve(Body& b, const cad::geom::Line& c) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.lines.size());
  b.lines.push_back(c);
  return {CurveKind::line, index};
}
inline CurveRef add_curve(Body& b, const cad::geom::Circle& c) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.circles.size());
  b.circles.push_back(c);
  return {CurveKind::circle, index};
}
inline CurveRef add_curve(Body& b, const cad::geom::Ellipse& c) {
  const std::uint32_t index = static_cast<std::uint32_t>(b.ellipses.size());
  b.ellipses.push_back(c);
  return {CurveKind::ellipse, index};
}

// --- Reading and writing a record -------------------------------------------------------------

// The record a handle names: b.<array>[h.index]. Unchecked — the precondition is that h is valid and
// in range for b, which in_range tests. The non-const form is how an operation edits a record.
inline Lump& at(Body& b, LumpId h) noexcept { return b.lumps[h.index]; }
inline Shell& at(Body& b, ShellId h) noexcept { return b.shells[h.index]; }
inline Face& at(Body& b, FaceId h) noexcept { return b.faces[h.index]; }
inline Loop& at(Body& b, LoopId h) noexcept { return b.loops[h.index]; }
inline Coedge& at(Body& b, CoedgeId h) noexcept { return b.coedges[h.index]; }
inline Edge& at(Body& b, EdgeId h) noexcept { return b.edges[h.index]; }
inline Vertex& at(Body& b, VertexId h) noexcept { return b.vertices[h.index]; }
inline const Lump& at(const Body& b, LumpId h) noexcept { return b.lumps[h.index]; }
inline const Shell& at(const Body& b, ShellId h) noexcept { return b.shells[h.index]; }
inline const Face& at(const Body& b, FaceId h) noexcept { return b.faces[h.index]; }
inline const Loop& at(const Body& b, LoopId h) noexcept { return b.loops[h.index]; }
inline const Coedge& at(const Body& b, CoedgeId h) noexcept { return b.coedges[h.index]; }
inline const Edge& at(const Body& b, EdgeId h) noexcept { return b.edges[h.index]; }
inline const Vertex& at(const Body& b, VertexId h) noexcept { return b.vertices[h.index]; }

// True when h names a slot this body has: h.valid() and h.index below the size of its array. The
// checked test to use before `at` on a handle that came from outside. Says nothing about `alive`.
inline bool in_range(const Body& b, LumpId h) noexcept { return h.valid() && h.index < b.lumps.size(); }
inline bool in_range(const Body& b, ShellId h) noexcept { return h.valid() && h.index < b.shells.size(); }
inline bool in_range(const Body& b, FaceId h) noexcept { return h.valid() && h.index < b.faces.size(); }
inline bool in_range(const Body& b, LoopId h) noexcept { return h.valid() && h.index < b.loops.size(); }
inline bool in_range(const Body& b, CoedgeId h) noexcept { return h.valid() && h.index < b.coedges.size(); }
inline bool in_range(const Body& b, EdgeId h) noexcept { return h.valid() && h.index < b.edges.size(); }
inline bool in_range(const Body& b, VertexId h) noexcept { return h.valid() && h.index < b.vertices.size(); }

// The vertex a coedge starts and ends at, following its sense: `start` is edge.v0 when `reversed` is
// false and edge.v1 when true, `end` the other one (docs/algorithms/brep-validity-and-euler.md,
// "Terms"). Precondition: the coedge and its edge are both in range.
inline VertexId start(const Body& b, CoedgeId c) noexcept {
  const Coedge& co = at(b, c);
  const Edge& e = at(b, co.edge);
  return co.reversed ? e.v1 : e.v0;
}
inline VertexId end(const Body& b, CoedgeId c) noexcept {
  const Coedge& co = at(b, c);
  const Edge& e = at(b, co.edge);
  return co.reversed ? e.v0 : e.v1;
}

}  // namespace cad::topo
