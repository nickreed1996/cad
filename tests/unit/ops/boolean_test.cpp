// boolean_test.cpp — acceptance tests for T-117: boolean_op in cad/ops/boolean.hpp.
//
// - two boxes, one through the other: unite, intersect and subtract give valid bodies (check_topology and
//   check_geometry empty, a closed oriented mesh) with the exact volumes, face counts, face sources and
//   vertex order;
// - a plate with a through hole and a bar across it: the three volumes in closed form;
// - random convex prisms in generic position: vol(A u B) + vol(A n B) = vol(A) + vol(B) and
//   vol(A - B) = vol(A) - vol(A n B), every result valid, every face on its source plane (flipped for
//   the faces of b in subtract);
// - the same call twice gives the same body, bit for bit;
// - errors: a bad tolerance, each stage's error passed on, and a result build_body refuses.
#include "cad/ops/boolean.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace ops = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::BooleanError;
using Op = ops::BooleanOp;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

t::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return ops::make_prism({{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}, Vec3{0, 0, z1 - z0}, kTol).body;
}

std::uint64_t rng_state = 0xB0013A7EULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * 0x1.0p-53;
}
double grid(double v) { return std::round(v * 1024.0) / 1024.0; }

t::Body random_prism(double cx, double cy, double cz) {
  std::vector<Point3> base;
  const int n = 3 + static_cast<int>(urand() * 5.0);
  const double r = 1.0 + 2.0 * urand();
  for (int k = 0; k < n; ++k) {
    const double a = 6.283185307179586 * (static_cast<double>(k) + 0.6 * urand()) / static_cast<double>(n);
    base.push_back(Point3{grid(cx + r * std::cos(a)), grid(cy + r * std::sin(a)), grid(cz)});
  }
  const Vec3 h{grid(urand() - 0.5), grid(urand() - 0.5), grid(1.5 + 2.0 * urand())};
  return ops::make_prism(base, h, kTol).body;
}

t::Body plate() {
  const ops::PrismBuild pb = ops::make_prism({{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}, Vec3{0, 0, 2}, kTol);
  t::Body b = pb.body;
  const std::optional<ops::ThroughHole> th =
      ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, {{3, 3, 2}, {7, 3, 2}, {7, 7, 2}, {3, 7, 2}}, Vec3{0, 0, -2});
  for (std::size_t f = th->first_side.index; f < th->first_side.index + 4u; ++f) {
    const t::CoedgeId c = t::at(b, b.faces[f].first_loop).first;
    const Point3 p0 = t::at(b, t::start(b, c)).point;
    const Point3 p1 = t::at(b, t::end(b, c)).point;
    const Point3 p2 = t::at(b, t::end(b, t::at(b, c).next)).point;
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(p0, cad::math::cross(p1 - p0, p2 - p1), p1 - p0, 0.0));
  }
  for (t::Edge& e : b.edges) {
    if (!e.alive || e.curve.kind != t::CurveKind::none) continue;
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
  return b;
}

double volume(const t::Body& b) { return t::polyhedron_volume(b).value_or(std::numeric_limits<double>::quiet_NaN()); }

// A result is a valid closed body whose faces lie on their source planes (flipped for flipped faces)
// and whose edges are lines from v0 to v1. Returns the number of failed checks.
int check_result(const t::Body& a, const t::Body& b, Op op, const ops::BooleanResult& r) {
  int bad = 0;
  const auto fail = [&bad](bool ok) { bad += ok ? 0 : 1; };
  fail(r.error == E::none);
  fail(t::check_topology(r.body).empty());
  fail(t::check_geometry(r.body).empty());
  const cad::mesh::MeshBuild m = cad::mesh::mesh_polyhedron(r.body);
  fail(m.error == cad::mesh::MeshError::none && cad::mesh::is_closed_oriented(m.mesh));
  if (r.source.size() != r.body.faces.size()) return bad + 1;
  for (std::size_t f = 0; f < r.body.faces.size(); ++f) {
    const ops::FaceSource& s = r.source[f];
    fail(s.flipped == (op == Op::subtract && s.which == 1));
    const t::Body& x = s.which == 0 ? a : b;
    const cad::geom::Plane& src = x.planes[x.faces[s.face.index].surface.index];
    const cad::geom::Plane& pl = r.body.planes[r.body.faces[f].surface.index];
    fail(!r.body.faces[f].reversed && same(pl.origin.x, src.origin.x) && same(pl.origin.y, src.origin.y) &&
         same(pl.origin.z, src.origin.z) && same(pl.x_dir.x, src.x_dir.x) && same(pl.x_dir.z, src.x_dir.z));
    const double sg = s.flipped ? -1.0 : 1.0;
    fail(same(pl.normal.x, sg * src.normal.x) && same(pl.normal.y, sg * src.normal.y) &&
         same(pl.normal.z, sg * src.normal.z) && same(pl.y_dir.x, sg * src.y_dir.x) &&
         same(pl.y_dir.y, sg * src.y_dir.y) && same(pl.y_dir.z, sg * src.y_dir.z));
  }
  for (const t::Edge& e : r.body.edges) {
    const Point3 p = r.body.vertices[e.v0.index].point, q = r.body.vertices[e.v1.index].point;
    fail(e.curve.kind == t::CurveKind::line && same(e.t0, 0.0) && same(e.t1, cad::math::length(q - p)));
    const cad::geom::Line& ln = r.body.lines[e.curve.index];
    fail(same(ln.origin.x, p.x) && same(ln.origin.y, p.y) && same(ln.origin.z, p.z));
  }
  return bad;
}

}  // namespace

CAD_TEST(box_through_box) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::BooleanResult u = ops::boolean_op(a, b, Op::unite, kTol);
  const ops::BooleanResult n = ops::boolean_op(a, b, Op::intersect, kTol);
  const ops::BooleanResult s = ops::boolean_op(a, b, Op::subtract, kTol);
  CAD_CHECK(check_result(a, b, Op::unite, u) == 0);
  CAD_CHECK(check_result(a, b, Op::intersect, n) == 0);
  CAD_CHECK(check_result(a, b, Op::subtract, s) == 0);
  CAD_CHECK(same(volume(u.body), 80.0) && same(volume(n.body), 16.0) && same(volume(s.body), 48.0));
  // Unite: A's top and bottom frames, A's 4 sides, B's top and bottom, the bands of B's sides above and
  // below A. Intersect: the squares in A's top and bottom, the middle bands. Subtract: A's frames and
  // sides, the middle bands flipped (the walls of the square hole).
  CAD_REQUIRE(u.body.faces.size() == 16u && n.body.faces.size() == 6u && s.body.faces.size() == 10u);
  const std::uint32_t uw[16][2] = {{0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5}, {1, 0}, {1, 1},
                                   {1, 2}, {1, 2}, {1, 3}, {1, 3}, {1, 4}, {1, 4}, {1, 5}, {1, 5}};
  for (std::size_t f = 0; f < 16; ++f) CAD_CHECK(u.source[f].which == uw[f][0] && u.source[f].face.index == uw[f][1]);
  const std::uint32_t nw[6][2] = {{0, 0}, {0, 1}, {1, 2}, {1, 3}, {1, 4}, {1, 5}};
  for (std::size_t f = 0; f < 6; ++f) CAD_CHECK(n.source[f].which == nw[f][0] && n.source[f].face.index == nw[f][1]);
  for (std::size_t f = 0; f < 10; ++f)
    CAD_CHECK(s.source[f].which == (f < 6 ? 0u : 1u) && s.source[f].face.index == (f < 6 ? f : f - 4));
  // Vertices: the used global ids in ascending order. Subtract uses A's 8 vertices and the 8 crossings.
  CAD_REQUIRE(s.body.vertices.size() == 16u && n.body.vertices.size() == 8u && u.body.vertices.size() == 24u);
  CAD_CHECK(same(s.body.vertices[0].point.x, a.vertices[0].point.x) && same(s.body.vertices[7].point.z, a.vertices[7].point.z));
  // Crossing 0 is B's edge 4 through A's top at (1, 1, 4); crossing 7 is B's edge 7 through A's bottom at (1, 3, 0).
  CAD_CHECK(same(s.body.vertices[8].point.x, 1.0) && same(s.body.vertices[8].point.y, 1.0) && same(s.body.vertices[8].point.z, 4.0));
  CAD_CHECK(same(s.body.vertices[15].point.x, 1.0) && same(s.body.vertices[15].point.y, 3.0) && same(s.body.vertices[15].point.z, 0.0));
  CAD_CHECK(same(n.body.vertices[0].point.z, 4.0) && same(s.body.vertices[0].tol, kTol) && same(s.body.tol, kTol));
  // Swapped: B minus A is B's two end blocks... not connected, refused by build_body.
  const ops::BooleanResult ba = ops::boolean_op(b, a, Op::subtract, kTol);
  CAD_CHECK(ba.error == E::build && ba.build == t::BuildError::not_connected && ba.body.faces.empty());
  // Unite and intersect are symmetric in volume.
  CAD_CHECK(same(volume(ops::boolean_op(b, a, Op::unite, kTol).body), 80.0));
  CAD_CHECK(same(volume(ops::boolean_op(b, a, Op::intersect, kTol).body), 16.0));
}

CAD_TEST(plate_hole_and_bar) {
  const t::Body a = plate();
  const t::Body b = box(5, 1, -1, 6, 9, 3);
  // The plate is 200 - 32 = 168; the bar is 1 x 8 x 4 = 32; they share 1 x (2 + 2) x 2 = 8.
  const ops::BooleanResult u = ops::boolean_op(a, b, Op::unite, kTol);
  const ops::BooleanResult n = ops::boolean_op(a, b, Op::intersect, kTol);
  const ops::BooleanResult s = ops::boolean_op(a, b, Op::subtract, kTol);
  CAD_CHECK(check_result(a, b, Op::unite, u) == 0);
  CAD_CHECK(check_result(a, b, Op::subtract, s) == 0);
  CAD_CHECK(std::fabs(volume(u.body) - 192.0) <= 1e-9 && std::fabs(volume(s.body) - 160.0) <= 1e-9);
  // The intersection is two separate blocks: refused by build_body.
  CAD_CHECK(n.error == E::build && n.build == t::BuildError::not_connected);
}

CAD_TEST(random_prisms) {
  int checked = 0;
  int overlapping = 0;
  for (int trial = 0; trial < 100; ++trial) {
    const t::Body a = random_prism(0, 0, 0);
    const t::Body b = random_prism(grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0));
    const ops::BooleanResult n = ops::boolean_op(a, b, Op::intersect, kTol);
    if (n.error == E::points) continue;  // a degenerate draw
    const ops::BooleanResult u = ops::boolean_op(a, b, Op::unite, kTol);
    const ops::BooleanResult s = ops::boolean_op(a, b, Op::subtract, kTol);
    ++checked;
    const double va = volume(a), vb = volume(b);
    if (n.error == E::build) {  // disjoint: the intersection has no faces
      CAD_CHECK(n.build == t::BuildError::no_faces);
      continue;
    }
    ++overlapping;
    CAD_CHECK(check_result(a, b, Op::intersect, n) == 0);
    CAD_CHECK(check_result(a, b, Op::unite, u) == 0);
    const double vn = volume(n.body), vu = volume(u.body);
    const double scale = va + vb;
    CAD_CHECK(std::fabs(vu + vn - va - vb) <= 1e-10 * scale);
    CAD_CHECK(vn > 0.0 && vn <= va * (1.0 + 1e-12) && vn <= vb * (1.0 + 1e-12));  // equal when one contains the other
    // A - B can come apart into pieces, or hold B as a cavity (a second shell): both refused; when it builds, its volume is vol(A) - vol(A n B).
    if (s.error == E::none) {
      CAD_CHECK(check_result(a, b, Op::subtract, s) == 0);
      CAD_CHECK(std::fabs(volume(s.body) - (va - vn)) <= 1e-10 * scale);
    } else {
      CAD_CHECK(s.error == E::build && s.build == t::BuildError::not_connected);
    }
  }
  CAD_CHECK(checked >= 90 && overlapping >= 50);
}

CAD_TEST(deterministic) {
  const t::Body a = random_prism(0, 0, 0);
  const t::Body b = random_prism(0.5, 0.25, 0.75);
  const ops::BooleanResult r1 = ops::boolean_op(a, b, Op::subtract, kTol);
  const ops::BooleanResult r2 = ops::boolean_op(a, b, Op::subtract, kTol);
  CAD_REQUIRE(r1.error == r2.error);
  CAD_REQUIRE(r1.body.vertices.size() == r2.body.vertices.size() && r1.body.edges.size() == r2.body.edges.size() &&
              r1.body.faces.size() == r2.body.faces.size());
  for (std::size_t k = 0; k < r1.body.vertices.size(); ++k)
    CAD_CHECK(same(r1.body.vertices[k].point.x, r2.body.vertices[k].point.x) &&
              same(r1.body.vertices[k].point.y, r2.body.vertices[k].point.y) &&
              same(r1.body.vertices[k].point.z, r2.body.vertices[k].point.z));
  for (std::size_t k = 0; k < r1.body.edges.size(); ++k)
    CAD_CHECK(r1.body.edges[k].v0 == r2.body.edges[k].v0 && r1.body.edges[k].v1 == r2.body.edges[k].v1);
}

CAD_TEST(errors) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  for (const double tol : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    const ops::BooleanResult r = ops::boolean_op(a, b, Op::unite, tol);
    CAD_CHECK(r.error == E::bad_tolerance && r.body.faces.empty() && r.source.empty());
  }
  // B standing on A's top: boolean_points refuses it; its error, which, edge and face are passed on.
  {
    const ops::PointsResult p = ops::boolean_points(a, box(1, 1, 4, 3, 3, 6));
    const ops::BooleanResult r = ops::boolean_op(a, box(1, 1, 4, 3, 3, 6), Op::unite, kTol);
    CAD_CHECK(r.error == E::points && r.points == ops::PointsError::edge_in_plane && r.which == p.which &&
              r.edge == p.edge && r.face == p.face && r.body.faces.empty());
  }
  // A face that cannot be meshed: boolean_points reports mesh_failed first.
  {
    t::Body bb = b;
    bb.faces[3].surface = t::SurfaceRef{};
    const ops::BooleanResult r = ops::boolean_op(a, bb, Op::subtract, kTol);
    CAD_CHECK(r.error == E::points && r.points == ops::PointsError::mesh_failed && r.which == 1u && r.face.index == 3u);
  }
  // Disjoint boxes: unite has two shells (not connected), intersect has no faces.
  {
    const t::Body far = box(10, 10, 10, 11, 11, 11);
    const ops::BooleanResult u = ops::boolean_op(a, far, Op::unite, kTol);
    CAD_CHECK(u.error == E::build && u.build == t::BuildError::not_connected);
    const ops::BooleanResult n = ops::boolean_op(a, far, Op::intersect, kTol);
    CAD_CHECK(n.error == E::build && n.build == t::BuildError::no_faces);
    // Subtracting a disjoint body gives A back: same volume, same faces, all from A.
    const ops::BooleanResult s = ops::boolean_op(a, far, Op::subtract, kTol);
    CAD_CHECK(check_result(a, far, Op::subtract, s) == 0 && same(volume(s.body), 64.0) && s.body.faces.size() == 6u);
  }
}
