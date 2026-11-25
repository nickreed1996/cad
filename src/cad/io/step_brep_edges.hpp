// step_brep_edges.hpp — the first half of the B-rep part of the STEP writer: a body's vertices, the
// curves its edges use, and the edges themselves (docs/algorithms/step.md, "The entity subset"). The
// second half — faces, shell and solid — refers to the instance numbers returned here.
//
// What phase 1 refuses. Only plane, cylinder and cone surfaces and line and circle curves are written:
// no op makes a body with any other yet, and a file another tool misreads is worse than a clear refusal
// that names the face or the edge at fault. A body must have exactly one live shell:
// MANIFOLD_SOLID_BREP holds one closed shell, and a body with voids needs BREP_WITH_VOIDS, later.
//
// The order. Vertices, then lines, then circles, then edges. Every VERTEX_POINT refers to a
// CARTESIAN_POINT added just before it and every EDGE_CURVE names a vertex and a curve already in the
// file, so every reference points back and the file reads top to bottom (cad/io/step_file.hpp).
//
// One curve, one instance. A curve several edges use is written once, so geometry shared in the body
// stays shared in the file. A curve no live edge uses is not written and its id is 0.
//
// same_sense is always .T.: an edge runs along its curve from t0 at v0 to t1 at v1 with t0 < t1, which
// is the curve's own direction. A closed circle edge has v0 == v1; the one VERTEX_POINT is written at
// both of its ends.
//
// Dead records. A face, edge, vertex or shell with alive false is never looked at and gets no instance;
// its id is 0, which is the "not written" value of the returned vectors.
//
// Cost: linear in the body — one pass per record kind, a fixed number of instances per record.
// Thread safety: both functions read the body, so it can be shared; step_brep_edges appends to the
// StepFile it is given, so one StepFile must be written by one thread at a time.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/io/step_file.hpp"
#include "cad/io/step_geometry.hpp"
#include "cad/topo/body.hpp"

namespace cad::io {

// Why a body cannot be written by phase 1: none when it can, otherwise the first fault found.
enum class StepBrepError : std::uint8_t { none, surface, curve, shells };

// The check result: the error and the index it names — surface → the face index, curve → the edge
// index, shells → the number of live shells, none → 0.
struct StepBrepCheck {
  StepBrepError error = StepBrepError::none;
  std::uint32_t index = 0;
};

// The instance number written for each record, indexed like the body's arrays; 0 where nothing was
// written for that record. Every number is one to refer to with step_ref.
struct StepBrepIds {
  std::vector<int> vertices; // the VERTEX_POINT of body.vertices[i]
  std::vector<int> lines;    // the LINE of body.lines[i]
  std::vector<int> circles;  // the CIRCLE of body.circles[i]
  std::vector<int> edges;    // the EDGE_CURVE of body.edges[i]
};

// Whether phase 1 can write body, returning at the first failure: each live face in index order, and
// one whose surface.kind is neither plane, cylinder nor cone gives {surface, face index}; then each live
// edge, and one whose curve.kind is neither line nor circle gives {curve, edge index}; then the live
// shells, and a count other than 1 gives {shells, that count}. Otherwise {none, 0}. Dead records are
// never looked at. In: body, read only, so it can be shared between threads.
inline StepBrepCheck step_brep_check(const topo::Body& body) {
  for (std::size_t i = 0; i < body.faces.size(); ++i) {
    if (!body.faces[i].alive)
      continue;
    const topo::SurfaceKind kind = body.faces[i].surface.kind;
    if (kind != topo::SurfaceKind::plane && kind != topo::SurfaceKind::cylinder &&
        kind != topo::SurfaceKind::cone)
      return {StepBrepError::surface, static_cast<std::uint32_t>(i)};
  }
  for (std::size_t i = 0; i < body.edges.size(); ++i) {
    if (!body.edges[i].alive)
      continue;
    const topo::CurveKind kind = body.edges[i].curve.kind;
    if (kind != topo::CurveKind::line && kind != topo::CurveKind::circle)
      return {StepBrepError::curve, static_cast<std::uint32_t>(i)};
  }
  std::uint32_t live = 0;
  for (const topo::Shell& shell : body.shells) {
    if (shell.alive)
      ++live;
  }
  if (live != 1)
    return {StepBrepError::shells, live};
  return {};
}

// Writes body's vertices, the curves its live edges use, and its live edges, into file, and returns the
// instance numbers. Precondition: step_brep_check(body) is {none, 0} and every live edge's v0 and v1 are
// live vertices — a curve kind or an index outside the body's arrays is not checked here. The four
// result vectors are sized to the body's arrays and start at 0; then in this order: each live vertex's
// CARTESIAN_POINT and VERTEX_POINT; each line some live edge uses, through step_line; each circle some
// live edge uses, through step_circle; each live edge as EDGE_CURVE('',#v0,#v1,#c,.T.). A curve no live
// edge uses keeps 0, as does anything dead. In: file, appended to, and body, read only. Out: the ids, in
// the four vectors above. Cost: linear in the body.
inline StepBrepIds step_brep_edges(StepFile& file, const topo::Body& body) {
  StepBrepIds ids;
  ids.vertices.resize(body.vertices.size(), 0);
  ids.lines.resize(body.lines.size(), 0);
  ids.circles.resize(body.circles.size(), 0);
  ids.edges.resize(body.edges.size(), 0);

  // A curve is used when some live edge names it.
  std::vector<char> line_used(body.lines.size(), 0);
  std::vector<char> circle_used(body.circles.size(), 0);
  for (const topo::Edge& edge : body.edges) {
    if (!edge.alive)
      continue;
    if (edge.curve.kind == topo::CurveKind::line)
      line_used[edge.curve.index] = 1;
    else if (edge.curve.kind == topo::CurveKind::circle)
      circle_used[edge.curve.index] = 1;
  }

  for (std::size_t i = 0; i < body.vertices.size(); ++i) {
    if (!body.vertices[i].alive)
      continue;
    const int p = step_point(file, body.vertices[i].point);
    ids.vertices[i] = step_add(file, "VERTEX_POINT(''," + step_ref(p) + ")");
  }
  for (std::size_t i = 0; i < body.lines.size(); ++i) {
    if (!line_used[i])
      continue;
    ids.lines[i] = step_line(file, body.lines[i]);
  }
  for (std::size_t i = 0; i < body.circles.size(); ++i) {
    if (!circle_used[i])
      continue;
    ids.circles[i] = step_circle(file, body.circles[i]);
  }
  for (std::size_t i = 0; i < body.edges.size(); ++i) {
    const topo::Edge& edge = body.edges[i];
    if (!edge.alive)
      continue;
    const int curve = edge.curve.kind == topo::CurveKind::line
                          ? ids.lines[edge.curve.index]
                          : ids.circles[edge.curve.index];
    ids.edges[i] = step_add(file, "EDGE_CURVE(''," + step_ref(ids.vertices[edge.v0.index]) + "," +
                                      step_ref(ids.vertices[edge.v1.index]) + "," + step_ref(curve) +
                                      ",.T.)");
  }
  return ids;
}

} // namespace cad::io
