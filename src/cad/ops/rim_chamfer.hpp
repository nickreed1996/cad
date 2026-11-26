// rim_chamfer.hpp — add_rim_chamfer: a 45 degree chamfer whose two legs are `size` long, cut into
// the circular rim where a plane face meets a coaxial cylinder (T-310, D-027).
//
// What the rim is. The end of a round boss or shaft, the outer rim of a shaft's shoulder, the mouth
// of a round hole: there a plane face meets a cylinder in one circle. An edge break cuts a 45 degree
// chamfer into that corner. One rule covers both kinds — the chamfer takes `size` off the plane face
// and `size` off the wall — so a boss's rim shrinks and a hole's mouth widens:
//
//     a boss's end (wall not reversed)          a hole's mouth (wall reversed)
//     rim circle  r -> r - size                 rim circle  r -> r + size
//      / chamfer: cone      \                   \ chamfer: cone        /
//     | new circle, radius r |                   | new circle, radius r |
//     | wall: cylinder (new) |                   | wall: cylinder (new) |
//
// A boss of radius 20 with a 2 mm chamfer ends with a rim of radius 18 and a cone 2 high. This is
// the countersink's step (T-303, cad/ops/countersink.hpp) made general: there the rim is always a
// hole's mouth and the new radius is given; here the new radius is the rim's own radius less or plus
// `size`, and the wall may be a boss's outside rather than a hole's.
//
// The checks, in this order; the first failure returns with b unchanged and every handle invalid.
//   bad_edge — `rim` is not a live, closed circle edge.
//   bad_size — `size` is not finite and greater than tol.
//   not_rim — the rim's two faces are not one plane and one cylinder on the circle's axis: the
//     circle's centre must lie on the wall's axis within tol and the axis must be square to the
//     plane face's outward normal (within tol as a plain number, how far |dot| may be from 1).
//   bad_wall — the cylinder's face is not one loop of four coedges, rim, seam, far circle, seam,
//     with the seam joining the rim's vertex and the far circle's. Every wall the ops make has that
//     shape; the check guards the surgery below.
//   concave — the wall rises from the plane on its open side: an inside corner, the bottom of a hole
//     or the foot of a boss on a shoulder, where a chamfer would ADD material. That is a fillet
//     weld, not an edge break.
//   too_big — the chamfer would use up the wall or the end face inside the rim: more than tol of each
//     must be left, or a face would be thinner than the body's tolerance.
//
// The two topology calls. semv puts the new vertex M on the seam, `size` along the wall from the
// rim; mef joins M to itself around the wall, splitting the wall's face. The old face keeps the rim
// and becomes the chamfer; the new face gets the far circle and stays the wall.
//
// The cone convention. A cone's frame is at its narrow end and its radius there, opening toward the
// wide end along frame.normal. So for a hole the frame is `size` below the face, opening outward
// along n (the plane face's outward normal), with the rim's own radius; for a boss it is at the rim
// itself, opening back into the part along -n, with the new radius. Both frames are right-handed:
// y = normal x x_dir. The chamfer's face, the wall's old one, keeps its `reversed` flag.
//
// What is not checked: that a hole's wider mouth still fits in the face around it — a mouth has no
// end face to use up, so the caller tests that, as for a countersink (D-026 item 4).
//
// Cost: O(1) apart from the appends. Thread safety: changes b, so one caller at a time. Tolerances:
// only the caller's tol — no hidden epsilon.
//
// Only <cmath>, <cstdint>, <numbers>, <optional>, cad/geom/circle.hpp, cone.hpp, cylinder.hpp,
// line.hpp, plane.hpp, cad/math/point3.hpp, vec3.hpp, cad/topo/body.hpp, cad/topo/euler.hpp,
// cad/topo/geometry.hpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_rim_chamfer refused. none on success.
enum class RimChamferError : std::uint8_t {
  none,
  bad_edge,  // not a live, closed circle edge
  bad_size,  // size not finite and > tol
  not_rim,   // its two faces are not one plane and one cylinder on the circle's axis
  bad_wall,  // the cylinder's face is not one loop of four coedges: rim, seam, far circle, seam
  concave,   // the wall rises from the plane on its open side: an inside corner
  too_big,   // the chamfer would use up the wall, or the end face inside the rim
};

// What add_rim_chamfer made. Meaningful only when error is none; every other field is then default
// when it refused.
struct RimChamferBuild {
  RimChamferError error = RimChamferError::none;
  cad::topo::FaceId chamfer;   // the cone — the cylinder's old face
  cad::topo::FaceId wall;      // what is left of the cylinder — a new face
  cad::topo::EdgeId edge;      // the new circle between the two
  cad::topo::VertexId vertex;  // that circle's vertex, on the seam
};

// Cut a 45 degree chamfer with `size` long legs into the circular rim `rim`, changing `b` in place.
// In: `rim`, a live closed circle edge whose two faces are one plane and one cylinder on that
// circle's axis, the wall a single loop of rim, seam, far circle, seam — the end of a round boss or
// shaft, the outer rim of a shoulder, the mouth of a round hole; `size`, the leg length in mm, which
// must be finite and greater than tol; `tol`, the caller's length tolerance in mm. Out: the chamfer's
// cone (the wall's old face), the wall left behind it (a new face), the new circle between them and
// that circle's vertex on the seam; error names the first check that failed (file header), and b is
// unchanged when it refused. The rim's vertex and circle take the new radius — r - size on a boss,
// r + size on a hole — and the two seam edges get new lines. Not checked: that a hole's wider mouth
// fits in the face around it (D-026 item 4). Precondition: b has no topological defect. Not noexcept:
// the body's vectors may allocate.
inline RimChamferBuild add_rim_chamfer(cad::topo::Body& b, cad::topo::EdgeId rim, double size,
                                       double tol) {
  const auto refused = [](RimChamferError e) noexcept {
    RimChamferBuild out;
    out.error = e;
    return out;
  };

  if (!cad::topo::in_range(b, rim) || !cad::topo::at(b, rim).alive)
    return refused(RimChamferError::bad_edge);
  const cad::topo::Edge re = cad::topo::at(b, rim);
  if (re.v0 != re.v1 || re.curve.kind != cad::topo::CurveKind::circle ||
      !cad::topo::in_range(b, re.curve))
    return refused(RimChamferError::bad_edge);
  if (!std::isfinite(size) || !(size > tol))
    return refused(RimChamferError::bad_size);
  const cad::geom::Circle rc = b.circles[re.curve.index];

  // The rim's two faces: the end face (the plane) and the wall (the cylinder). wc is the rim's
  // coedge in the wall's loop.
  const cad::topo::CoedgeId r1 = re.coedge;
  const cad::topo::CoedgeId r2 = cad::topo::at(b, r1).partner;
  const cad::topo::FaceId f1 = cad::topo::at(b, cad::topo::at(b, r1).loop).face;
  const cad::topo::FaceId f2 = cad::topo::at(b, cad::topo::at(b, r2).loop).face;
  const bool f1_plane = cad::topo::at(b, f1).surface.kind == cad::topo::SurfaceKind::plane;
  const cad::topo::FaceId pf = f1_plane ? f1 : f2;
  const cad::topo::FaceId wf = f1_plane ? f2 : f1;
  const cad::topo::CoedgeId wc = f1_plane ? r2 : r1;
  const cad::topo::SurfaceRef ps = cad::topo::at(b, pf).surface;
  const cad::topo::SurfaceRef ws = cad::topo::at(b, wf).surface;
  if (ps.kind != cad::topo::SurfaceKind::plane || !cad::topo::in_range(b, ps) ||
      ws.kind != cad::topo::SurfaceKind::cylinder || !cad::topo::in_range(b, ws))
    return refused(RimChamferError::not_rim);
  const cad::geom::Plane P = b.planes[ps.index];
  const cad::geom::Cylinder cy = b.cylinders[ws.index];
  const cad::math::Vec3 n = cad::topo::at(b, pf).reversed ? -P.normal : P.normal;
  const cad::math::Point3 c = rc.frame.origin;
  if (cad::math::length(cad::math::cross(c - cy.frame.origin, cy.frame.normal)) > tol)
    return refused(RimChamferError::not_rim);
  if (std::fabs(std::fabs(cad::math::dot(cy.frame.normal, n)) - 1.0) > tol)
    return refused(RimChamferError::not_rim);

  // The wall must be one loop of four coedges — rim, seam, far circle, seam — the shape every op
  // leaves. The surgery below depends on it.
  const cad::topo::LoopId wl = cad::topo::at(b, wc).loop;
  if (!cad::topo::in_range(b, wl) || cad::topo::at(b, wf).first_loop != wl ||
      cad::topo::at(b, wl).next.valid())
    return refused(RimChamferError::bad_wall);
  const cad::topo::CoedgeId s1 = cad::topo::at(b, wc).next;
  const cad::topo::CoedgeId fc = cad::topo::at(b, s1).next;
  const cad::topo::CoedgeId s2 = cad::topo::at(b, fc).next;
  if (cad::topo::at(b, s2).next != wc || s1 == wc || fc == wc || s2 == wc)
    return refused(RimChamferError::bad_wall);
  const cad::topo::EdgeId seam = cad::topo::at(b, s1).edge;
  const cad::topo::EdgeId far = cad::topo::at(b, fc).edge;
  if (cad::topo::at(b, s2).edge != seam || far == rim || seam == rim)
    return refused(RimChamferError::bad_wall);
  const cad::topo::Edge fe = cad::topo::at(b, far);
  if (fe.v0 != fe.v1 || fe.curve.kind != cad::topo::CurveKind::circle ||
      !cad::topo::in_range(b, fe.curve))
    return refused(RimChamferError::bad_wall);
  const cad::topo::VertexId qv = re.v0;
  const cad::topo::Edge se = cad::topo::at(b, seam);
  const bool from_q = (se.v0 == qv);
  if (!((se.v0 == qv && se.v1 == fe.v0) || (se.v1 == qv && se.v0 == fe.v0)))
    return refused(RimChamferError::bad_wall);

  const cad::math::Point3 q = cad::topo::at(b, qv).point;
  const cad::math::Point3 fp = cad::topo::at(b, fe.v0).point;
  const double along = cad::math::dot(fp - q, n);
  if (!(along < -tol))
    return refused(RimChamferError::concave);

  const bool hole = cad::topo::at(b, wf).reversed;
  const double new_radius = hole ? rc.radius + size : rc.radius - size;
  if (!(-along - size > tol) || !(new_radius > tol))
    return refused(RimChamferError::too_big);

  // The points.
  const cad::math::Vec3 radial = (q - c) * (1.0 / rc.radius);
  const cad::math::Point3 mp = q + n * (-size);
  const cad::math::Point3 qn = c + radial * new_radius;
  const cad::math::Point3 cm = c + n * (-size);

  // The topology. semv puts the new vertex M on the seam `size` below the rim; mef joins M to itself
  // around the wall, splitting it into the chamfer (the old face, which keeps the rim) and the wall
  // that is left (the new face, which keeps the far circle).
  const cad::topo::SemvResult sv = *cad::topo::semv(b, seam, mp);
  const cad::topo::CoedgeId c1 = cad::topo::at(b, seam).coedge;
  const cad::topo::CoedgeId c2 = cad::topo::at(b, c1).partner;
  const cad::topo::CoedgeId e_fwd = cad::topo::at(b, c1).reversed ? c2 : c1;
  const cad::topo::CoedgeId n_rev = cad::topo::at(b, sv.n1).reversed ? sv.n1 : sv.n2;
  const cad::topo::CoedgeId a = from_q ? e_fwd : n_rev;
  const cad::topo::CoedgeId z = from_q ? n_rev : e_fwd;
  const cad::topo::MefResult mf = *cad::topo::mef(b, cad::topo::at(b, a).loop, a, z);

  // The cone. Its frame is at the narrow end and opens toward the wide one, right-handed with
  // y = normal x x_dir.
  const cad::geom::Cone cone =
      hole ? cad::geom::Cone{cad::geom::Plane{cm, P.x_dir, cad::math::cross(n, P.x_dir), n},
                             rc.radius, std::numbers::pi / 4}
           : cad::geom::Cone{cad::geom::Plane{c, P.x_dir, cad::math::cross(-n, P.x_dir), -n},
                             new_radius, std::numbers::pi / 4};
  const cad::topo::SurfaceRef cone_ref = cad::topo::add_surface(b, cone);
  cad::topo::at(b, wf).surface = cone_ref;

  // The rim's vertex and circle.
  cad::topo::at(b, qv).point = qn;
  b.circles[re.curve.index].radius = new_radius;

  // The new circle between chamfer and wall, copy of the far circle moved to cm. Its coedge in the
  // chamfer's loop is forward, so where the far circle's coedge in the wall runs backward the frame
  // is flipped and the parameters run the other way.
  cad::geom::Circle ci = b.circles[fe.curve.index];
  double t0 = fe.t0;
  double t1 = fe.t1;
  if (cad::topo::at(b, fc).reversed) {
    const double full = 2.0 * std::numbers::pi;
    ci.frame.y_dir = -ci.frame.y_dir;
    ci.frame.normal = -ci.frame.normal;
    t0 = full - fe.t1;
    t1 = full - fe.t0;
  }
  ci.frame.origin = cm;
  const cad::topo::CurveRef new_curve = cad::topo::add_curve(b, ci);
  cad::topo::Edge& new_edge = cad::topo::at(b, mf.edge);
  new_edge.curve = new_curve;
  new_edge.t0 = t0;
  new_edge.t1 = t1;

  // The two seam edges, after the rim's vertex moved.
  const auto reline = [&b](cad::topo::EdgeId e) {
    const cad::math::Point3 p0 = cad::topo::at(b, cad::topo::at(b, e).v0).point;
    const cad::math::Point3 p1 = cad::topo::at(b, cad::topo::at(b, e).v1).point;
    const cad::geom::Line rail = *cad::geom::line_through(p0, p1, 0.0);
    const double len = cad::math::length(p1 - p0);
    const cad::topo::CurveRef cr = cad::topo::add_curve(b, rail);
    cad::topo::Edge& rec = cad::topo::at(b, e);
    rec.curve = cr;
    rec.t0 = 0.0;
    rec.t1 = len;
  };
  reline(seam);
  reline(sv.edge);

  RimChamferBuild out;
  out.chamfer = wf;
  out.wall = mf.face;
  out.edge = mf.edge;
  out.vertex = sv.vertex;
  return out;
}

}  // namespace cad::ops
