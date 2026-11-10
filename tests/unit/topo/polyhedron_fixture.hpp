// polyhedron_fixture.hpp — test helper (not library code): builds a closed polyhedral Body from
// vertex positions and faces given as vertex-index cycles, using only cad/topo/body.hpp.
//
// Each face cycle must run counter-clockwise seen from outside (D-009 loop convention). Edges are
// created in order of first use; an edge's v0 is the start of its first use, so that use is the
// forward coedge and the other use (in the neighbouring face, running the other way) is reversed.
// Each face gets a plane through its first vertex with normal cross(p1 - p0, p2 - p0) and x
// direction p1 - p0; each edge a line from v0 with direction v1 - v0, t0 = 0, t1 = 1.
// One lump, one shell. The caller checks the result; this helper trusts its input.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace topo_test {

inline cad::topo::Body build_polyhedron(const std::vector<cad::math::Point3>& pts,
                                        const std::vector<std::vector<int>>& faces, double tol) {
  namespace t = cad::topo;
  t::Body b;
  b.tol = tol;
  const t::LumpId lump = t::add(b, t::Lump{});
  b.first_lump = lump;
  const t::ShellId shell = t::add(b, t::Shell{lump, t::FaceId{}, t::ShellId{}, true});
  t::at(b, lump).first_shell = shell;
  std::vector<t::VertexId> vs;
  for (const auto& p : pts) vs.push_back(t::add(b, t::Vertex{p, tol, true}));
  std::map<std::pair<int, int>, t::CoedgeId> first_use;  // keyed by (min, max) vertex index
  t::FaceId prev_face{};
  for (const auto& cyc : faces) {
    const std::size_t n = cyc.size();
    const auto p0 = pts[static_cast<std::size_t>(cyc[0])];
    const auto p1 = pts[static_cast<std::size_t>(cyc[1])];
    const auto p2 = pts[static_cast<std::size_t>(cyc[2])];
    const std::optional<cad::geom::Plane> pl =
        cad::geom::make_plane(p0, cad::math::cross(p1 - p0, p2 - p0), p1 - p0, 0.0);
    const t::FaceId f = t::add(b, t::Face{t::add_surface(b, *pl), false, shell, t::LoopId{}, t::FaceId{}, true});
    if (prev_face.valid()) t::at(b, prev_face).next = f;
    else t::at(b, shell).first_face = f;
    prev_face = f;
    const t::LoopId l = t::add(b, t::Loop{f, t::CoedgeId{}, t::VertexId{}, t::LoopId{}, true});
    t::at(b, f).first_loop = l;
    std::vector<t::CoedgeId> ring;
    for (std::size_t k = 0; k < n; ++k) {
      const int a = cyc[k];
      const int c = cyc[(k + 1) % n];
      const std::pair<int, int> key{a < c ? a : c, a < c ? c : a};
      const auto it = first_use.find(key);
      t::CoedgeId ce;
      if (it == first_use.end()) {
        const auto pa = pts[static_cast<std::size_t>(a)];
        const auto pc = pts[static_cast<std::size_t>(c)];
        const t::CurveRef line = t::add_curve(b, cad::geom::Line{pa, pc - pa});
        const t::EdgeId e = t::add(b, t::Edge{line, 0.0, 1.0, vs[static_cast<std::size_t>(a)],
                                               vs[static_cast<std::size_t>(c)], t::CoedgeId{}, tol, true});
        ce = t::add(b, t::Coedge{e, l, t::CoedgeId{}, t::CoedgeId{}, t::CoedgeId{}, false, true});
        t::at(b, e).coedge = ce;
        first_use.emplace(key, ce);
      } else {
        const t::CoedgeId other = it->second;
        ce = t::add(b, t::Coedge{t::at(b, other).edge, l, t::CoedgeId{}, t::CoedgeId{}, other, true, true});
        t::at(b, other).partner = ce;
      }
      ring.push_back(ce);
    }
    for (std::size_t k = 0; k < n; ++k) {
      t::at(b, ring[k]).next = ring[(k + 1) % n];
      t::at(b, ring[k]).prev = ring[(k + n - 1) % n];
    }
    t::at(b, l).first = ring[0];
  }
  return b;
}

// The unit tetrahedron: P0 origin, P1 +X, P2 +Y, P3 +Z; faces counter-clockwise from outside.
inline cad::topo::Body tetrahedron(double tol) {
  return build_polyhedron({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
                          {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}}, tol);
}

// The cube [0, 1]^3; faces counter-clockwise from outside.
inline cad::topo::Body cube(double tol) {
  return build_polyhedron({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}},
                          {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}, tol);
}

}  // namespace topo_test
