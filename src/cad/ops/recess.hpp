// recess.hpp — add_recess: the geometry of a recess cut into one planar face.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_recess failed. none on success. On failure the body is unchanged.
enum class RecessError : std::uint8_t {
  none,
  bad_face,       // face not in range or not alive
  not_planar,     // its surface is not a plane in range (kind != plane, or !t::in_range(b, surface))
  reversed_face,  // the face is reversed (its outward normal would be -plane.normal)
  bad_depth,      // depth not finite and > 0
  bad_ring,       // no edges, or one edge that is not an arc
  topology,       // add_recess_topology refused (the face has no usable outer loop)
};

// On success error == none and topo the entities made (add_recess_topology's result); on failure topo
// is empty (default).
struct RecessBuild {
  RecessError error = RecessError::none;
  RecessTopology topo;
};

// Cut ring (in the face's plane coordinates u, v; anticlockwise) depth deep into face.
inline RecessBuild add_recess(cad::topo::Body& b, cad::topo::FaceId face, const cad::geom::Ring& ring,
                              double depth) {
  namespace g = cad::geom;
  namespace t = cad::topo;
  RecessBuild out;

  // 1. The checks, in the order of RecessError.
  if (!t::in_range(b, face) || !t::at(b, face).alive) {
    out.error = RecessError::bad_face;
    return out;
  }
  const t::SurfaceRef surf = t::at(b, face).surface;
  if (surf.kind != t::SurfaceKind::plane || !t::in_range(b, surf)) {
    out.error = RecessError::not_planar;
    return out;
  }
  if (t::at(b, face).reversed) {
    out.error = RecessError::reversed_face;
    return out;
  }
  if (!std::isfinite(depth) || !(depth > 0.0)) {
    out.error = RecessError::bad_depth;
    return out;
  }
  const std::size_t m = ring.edges.size();
  if (m == 0 || (m == 1 && !ring.edges[0].arc)) {
    out.error = RecessError::bad_ring;
    return out;
  }

  // 2. The face's plane (a copy: the appends below may reallocate), the down vector, the ring points.
  const g::Plane P = b.planes[surf.index];
  const g::Vec3 down = P.normal * (-depth);
  std::vector<cad::math::Point3> q(m);
  for (std::size_t k = 0; k < m; ++k) {
    q[k] = g::point_at(P, ring.edges[k].start.x, ring.edges[k].start.y);
  }
  const std::optional<RecessTopology> built = add_recess_topology(b, face, q, down);
  if (!built) {
    out.error = RecessError::topology;
    return out;
  }
  const RecessTopology& tp = *built;

  // 3. The floor surface.
  const g::Plane floor_plane{P.origin + down, P.x_dir, P.y_dir, P.normal};
  t::at(b, tp.floor).surface = t::add_surface(b, floor_plane);
  t::at(b, tp.floor).reversed = false;

  // 3. The wall surfaces, one per ring edge.
  for (std::size_t k = 0; k < m; ++k) {
    const g::RingEdge& re = ring.edges[k];
    if (!re.arc) {
      const g::Vec3 d = q[(k + 1) % m] - q[k];
      const g::Plane wall = *g::make_plane(q[k], cad::math::cross(P.normal, d), d, 0.0);
      t::at(b, tp.walls[k]).surface = t::add_surface(b, wall);
      t::at(b, tp.walls[k]).reversed = false;
    } else {
      const g::Cylinder wall{
          g::Plane{g::point_at(P, re.center.x, re.center.y), P.x_dir, P.y_dir, P.normal}, re.radius};
      t::at(b, tp.walls[k]).surface = t::add_surface(b, wall);
      t::at(b, tp.walls[k]).reversed = true;
    }
  }

  // The line curve of one edge: along the edge from its v0, t0 = 0, t1 the length.
  const auto set_line = [&](t::EdgeId id) {
    t::Edge& e = t::at(b, id);
    const cad::math::Point3 a = t::at(b, e.v0).point;
    const cad::math::Point3 z = t::at(b, e.v1).point;
    const g::Line c = *g::line_through(a, z, 0.0);
    const double t1 = cad::math::length(z - a);
    e.curve = t::add_curve(b, c);
    e.t0 = 0.0;
    e.t1 = t1;
  };

  // The circle curve of the top or bottom edge over ring edge k, with (top) or without (bottom) the
  // floor offset, running with the ring or against it.
  const auto set_circle = [&](t::EdgeId id, std::size_t k, bool bottom, bool against) {
    const g::RingEdge& re = ring.edges[k];
    cad::math::Point3 c = g::point_at(P, re.center.x, re.center.y);
    if (bottom) {
      c = c + down;
    }
    g::Circle cir;
    double t0 = 0.0;
    double t1 = 0.0;
    if (against) {
      cir = g::Circle{g::Plane{c, P.x_dir, -P.y_dir, -P.normal}, re.radius};
      t0 = g::kTwoPi - re.t1;
      t1 = g::kTwoPi - re.t0;
    } else {
      cir = g::Circle{g::Plane{c, P.x_dir, P.y_dir, P.normal}, re.radius};
      t0 = re.t0;
      t1 = re.t1;
    }
    t::Edge& e = t::at(b, id);
    e.curve = t::add_curve(b, cir);
    e.t0 = t0;
    e.t1 = t1;
  };

  // 4. The curves: top edges, bottom edges, verticals.
  for (std::size_t k = 0; k < m; ++k) {
    if (ring.edges[k].arc) {
      set_circle(tp.top_edges[k], k, false, k == m - 1);
    } else {
      set_line(tp.top_edges[k]);
    }
  }
  for (std::size_t k = 0; k < m; ++k) {
    if (ring.edges[k].arc) {
      set_circle(tp.bottom_edges[k], k, true, m == 1 && k == 0);
    } else {
      set_line(tp.bottom_edges[k]);
    }
  }
  for (std::size_t k = 0; k < m; ++k) {
    set_line(tp.verticals[k]);
  }

  out.topo = tp;
  return out;
}

}  // namespace cad::ops
