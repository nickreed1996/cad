// compact_test.cpp — acceptance tests for T-435: topo::compact, the body's dead records removed and the
// live ones renumbered in their order (cad/topo/compact.hpp; D-065 point 8).
//
// - a body with dead records (a through hole's merged floor, a recess's dead bridge edge): no dead record
//   of any kind is left; the live counts are unchanged; the body is valid; every list (shells' faces,
//   faces' loops, loops' coedges) walks the same records in the same order; the face map sends each live
//   face to its rank and each dead one to kInvalidIndex; the STEP text and the mesh are unchanged;
// - a body with no dead record is unchanged; an empty body stays empty.
#include "cad/topo/compact.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/io/step_part.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

constexpr double kTol = 1e-6;

template <class R>
std::size_t live(const std::vector<R>& v) {
  std::size_t n = 0;
  for (const R& r : v)
    if (r.alive) ++n;
  return n;
}

template <class R>
bool all_alive(const std::vector<R>& v) {
  return live(v) == v.size();
}

// A block with a blind recess (a dead bridge edge) and a through hole (a dead floor face too): the
// recess from the top, then the floor of a second recess merged into the bottom by hand.
t::Body with_dead_records() {
  const o::RecessOpResult blind = o::round_hole(o::make_stock({100.0, 60.0, 20.0}, kTol).body, m::Vec3{0, 0, 1},
                                                {20.0, 20.0}, 3.0, 5.0, kTol);
  t::Body b = blind.body;
  const t::FaceId top = o::detail::find_access_face(b, m::Vec3{0, 0, 1}, m::Point3{70, 30, 20}, kTol);
  const t::FaceId bottom = o::detail::find_access_face(b, m::Vec3{0, 0, -1}, m::Point3{70, 30, 0}, kTol);
  const g::Plane P = b.planes[t::at(b, top).surface.index];
  const std::array<double, 2> c = g::project(P, m::Point3{70, 30, 20});
  const o::RecessBuild rb = o::add_recess(b, top, g::circle_ring(g::Point2{c[0], c[1]}, 4.0).ring, 20.0);
  if (rb.error != o::RecessError::none || !t::kfmrh(b, bottom, rb.topo.floor)) return t::Body{};
  return b;
}

// The handles a walk over the body's lists meets, as the indices of the records' positions among the
// live records of their kind (rank), so a walk before and after compact can be compared.
template <class R>
std::uint32_t rank(const std::vector<R>& v, std::uint32_t i) {
  std::uint32_t n = 0;
  for (std::uint32_t k = 0; k < i; ++k)
    if (v[k].alive) ++n;
  return n;
}

std::vector<std::uint32_t> walk(const t::Body& b) {
  std::vector<std::uint32_t> out;
  for (t::LumpId lp = b.first_lump; lp.valid(); lp = t::at(b, lp).next) {
    out.push_back(rank(b.lumps, lp.index));
    for (t::ShellId s = t::at(b, lp).first_shell; s.valid(); s = t::at(b, s).next) {
      out.push_back(rank(b.shells, s.index));
      for (t::FaceId f = t::at(b, s).first_face; f.valid(); f = t::at(b, f).next) {
        out.push_back(rank(b.faces, f.index));
        for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) {
          out.push_back(rank(b.loops, l.index));
          const t::CoedgeId c0 = t::at(b, l).first;
          if (!c0.valid()) continue;
          t::CoedgeId c = c0;
          do {
            const t::Coedge& ce = t::at(b, c);
            out.push_back(rank(b.coedges, c.index));
            out.push_back(rank(b.edges, ce.edge.index));
            out.push_back(ce.partner.valid() ? rank(b.coedges, ce.partner.index) : 0xFFFFFFFFu);
            out.push_back(rank(b.vertices, t::at(b, ce.edge).v0.index));
            c = ce.next;
          } while (c.valid() && !(c == c0));
        }
      }
    }
  }
  return out;
}

std::string step(const t::Body& b, const std::vector<std::string>& names) {
  return cad::io::step_part_text(b, names, "p", "0").text;
}

}  // namespace

CAD_TEST(dead_records_go) {
  t::Body b = with_dead_records();
  CAD_REQUIRE(!b.faces.empty());
  CAD_REQUIRE(!all_alive(b.faces) && !all_alive(b.edges));  // the floor and the bridges are dead
  const std::size_t faces = live(b.faces), loops = live(b.loops), coedges = live(b.coedges), edges = live(b.edges),
                    vertices = live(b.vertices), shells = live(b.shells), lumps = live(b.lumps);
  const std::size_t planes = b.planes.size(), circles = b.circles.size(), cylinders = b.cylinders.size();
  // Names for the live faces, the dead ones empty: what a build would hold.
  std::vector<std::string> names(b.faces.size());
  for (std::size_t f = 0; f < b.faces.size(); ++f)
    if (b.faces[f].alive) names[f] = "f" + std::to_string(f);
  std::vector<std::string> live_names;
  for (std::size_t f = 0; f < b.faces.size(); ++f)
    if (b.faces[f].alive) live_names.push_back(names[f]);
  const std::vector<std::uint32_t> before = walk(b);
  const std::string step_before = step(b, names);
  const cad::mesh::PartMesh mesh_before = cad::mesh::part_mesh(b);
  const std::vector<t::Face> old_faces = b.faces;

  const t::CompactMap map = t::compact(b);

  CAD_CHECK(all_alive(b.lumps) && all_alive(b.shells) && all_alive(b.faces) && all_alive(b.loops) &&
            all_alive(b.coedges) && all_alive(b.edges) && all_alive(b.vertices));
  CAD_CHECK(b.faces.size() == faces && b.loops.size() == loops && b.coedges.size() == coedges &&
            b.edges.size() == edges && b.vertices.size() == vertices && b.shells.size() == shells &&
            b.lumps.size() == lumps);
  // Geometry is not touched.
  CAD_CHECK(b.planes.size() == planes && b.circles.size() == circles && b.cylinders.size() == cylinders);
  CAD_CHECK(t::check_topology(b).empty() && t::check_geometry(b).empty());
  CAD_CHECK(walk(b) == before);
  // The face map: ranks for live faces, kInvalidIndex for dead ones.
  CAD_REQUIRE(map.faces.size() == old_faces.size());
  bool ranks = true;
  std::uint32_t n = 0;
  for (std::size_t f = 0; f < old_faces.size(); ++f) ranks = ranks && map.faces[f] == (old_faces[f].alive ? n++ : t::kInvalidIndex);
  CAD_CHECK(ranks);
  // The same STEP text with the names moved by the map, and the same mesh.
  CAD_CHECK(step(b, live_names) == step_before);
  const cad::mesh::PartMesh mesh_after = cad::mesh::part_mesh(b);
  CAD_CHECK(mesh_before.ok && mesh_after.ok && mesh_after.mesh.points.size() == mesh_before.mesh.points.size() &&
            mesh_after.mesh.tris == mesh_before.mesh.tris);
  // Twice is the same as once.
  const t::Body once = b;
  const t::CompactMap again = t::compact(b);
  CAD_CHECK(walk(b) == walk(once) && b.faces.size() == once.faces.size() && again.faces.size() == once.faces.size());
}

CAD_TEST(nothing_dead) {
  t::Body b = o::make_stock({10.0, 20.0, 30.0}, kTol).body;
  CAD_REQUIRE(all_alive(b.faces) && all_alive(b.edges) && all_alive(b.vertices));
  const t::Body copy = b;
  const t::CompactMap map = t::compact(b);
  CAD_CHECK(walk(b) == walk(copy) && b.faces.size() == copy.faces.size() && b.edges.size() == copy.edges.size());
  bool identity = map.faces.size() == b.faces.size();
  for (std::size_t f = 0; f < map.faces.size(); ++f) identity = identity && map.faces[f] == f;
  CAD_CHECK(identity);
  t::Body empty;
  const t::CompactMap e = t::compact(empty);
  CAD_CHECK(e.faces.empty() && empty.faces.empty() && !empty.first_lump.valid());
}

CAD_TEST(a_vertex_loop_after_dead_records) {
  // A dead lump, shell, face, loop and vertex first, then mvfs: a live lump whose one face has a loop
  // with no coedge, only a vertex. After compact every handle names the record's new place: the lump
  // list starts at 0 and the loop's vertex is 0.
  t::Body b;
  t::add(b, t::Lump{t::ShellId{}, t::LumpId{}, false});
  t::add(b, t::Shell{t::LumpId{}, t::FaceId{}, t::ShellId{}, false});
  t::Face dead_face;
  dead_face.alive = false;
  t::add(b, dead_face);
  t::Loop dead_loop;
  dead_loop.alive = false;
  t::add(b, dead_loop);
  t::Vertex dead_vertex;
  dead_vertex.alive = false;
  t::add(b, dead_vertex);
  const t::MvfsResult r = t::mvfs(b, m::Point3{1.0, 2.0, 3.0});
  CAD_REQUIRE(r.lump.index == 1u && r.vertex.index == 1u && b.first_lump == r.lump);
  const t::CompactMap map = t::compact(b);
  CAD_CHECK(b.lumps.size() == 1u && b.shells.size() == 1u && b.faces.size() == 1u && b.loops.size() == 1u &&
            b.vertices.size() == 1u);
  CAD_CHECK(b.first_lump.valid() && b.first_lump.index == 0u);
  CAD_CHECK(t::at(b, t::make_handle<t::LoopTag>(0)).vertex.index == 0u);
  CAD_CHECK(t::at(b, t::make_handle<t::LoopTag>(0)).face.index == 0u && t::at(b, t::make_handle<t::FaceTag>(0)).shell.index == 0u);
  CAD_CHECK(map.faces.size() == 2u && map.faces[0] == t::kInvalidIndex && map.faces[1] == 0u);
  CAD_CHECK(t::check_topology(b).empty());
}
