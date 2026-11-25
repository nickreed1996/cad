// step_brep.hpp — the second half of the B-rep part of the STEP writer: the surfaces the faces use,
// every face with its loops, the closed shell and the solid, all on top of the vertices and edges
// step_brep_edges wrote (docs/algorithms/step.md, "The entity subset"). The product structure around
// the solid is the next task.
//
// Bottom-up. Each surface is written before the faces that name it, each face before the shell that
// holds it and the shell before the solid, so every reference names an instance already in the file and
// the file reads top to bottom (cad/io/step_file.hpp).
//
// One surface, one instance. A plane, cylinder or cone several faces use is written once. A surface no
// live face names is not written at all.
//
// Face names. ADVANCED_FACE's name attribute holds the generative name of the face (SPEC §11.3): a CAM
// or inspection tool that shows face names shows cable_slot.floor.
//
// same_sense is .F. exactly for a face whose reversed flag is true: the kernel's outward normal of a
// reversed face is its surface normal negated, which is what STEP's face normal is when same_sense is
// false; an unreversed face takes the surface normal itself, so .T.
//
// A bound's orientation is always .T.: every loop of a face runs with the face on its left seen from
// outside, which is STEP's rule for a bound whose orientation is true.
//
// Outer bound. A face's first loop is its FACE_OUTER_BOUND and every later loop of the next chain a
// FACE_BOUND; the ADVANCED_FACE lists its bounds in that order.
//
// Seam. An edge a loop uses twice, once each way, is two ORIENTED_EDGEs on the one EDGE_CURVE, one with
// orientation .T. and one with .F. That is how STEP writes the seam of a periodic surface.
//
// Dead records. A face with alive false is not written, and its loops, coedges and surface are never
// looked at. step_brep writes nothing when step_brep_check refuses the body, so a refused body leaves
// the file unchanged.
//
// Cost: linear in the body — one pass per record kind, a fixed number of instances per record.
// Thread safety: both functions read the body, so it can be shared; they append to the StepFile they
// are given, so one StepFile must be written by one thread at a time.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_brep_edges.hpp"
#include "cad/io/step_file.hpp"
#include "cad/io/step_geometry.hpp"
#include "cad/io/step_text.hpp"
#include "cad/topo/body.hpp"

namespace cad::io {

// The result of step_brep: the check, and the solid's instance number (0 when refused).
struct StepBrep {
  StepBrepCheck check;
  int solid = 0;
};

// Writes body's surfaces, faces, shell and solid into file, on top of the instances ids refers to, and
// returns the MANIFOLD_SOLID_BREP's number. Precondition: step_brep_check(body) is {none, 0} and ids is
// what step_brep_edges(file, body) returned — a surface kind or an index outside the body's arrays is
// not checked here. In: file, appended to; body, read only, so it can be shared between threads;
// names[f] the name of face f, with names.size() == body.faces.size(); part_name the
// MANIFOLD_SOLID_BREP name. Then in this order: each plane some live face names, through step_plane, in
// index order, then each cylinder some live face names, through step_cylinder, in index order, then each
// cone some live face names, through step_cone, in index order; each live face in index order — its
// loops in chain order from first_loop, each loop's coedges in chain order as
// ORIENTED_EDGE('',*,*,#edge,.T.) with .F. for a reversed coedge, then the EDGE_LOOP holding their refs,
// then FACE_OUTER_BOUND for the face's first loop and FACE_BOUND for every later one, all orientation
// .T., then ADVANCED_FACE with the face name, its bound refs in order, its surface and same_sense .F.
// only for a reversed face; then CLOSED_SHELL with the face refs in face order; then
// MANIFOLD_SOLID_BREP(part_name, #shell). A dead face gets nothing, and so does a surface no live face
// names. Cost: linear in the body.
inline int step_brep_faces(StepFile& file, const topo::Body& body, const StepBrepIds& ids,
                           std::span<const std::string> names, std::string_view part_name) {
  std::vector<char> plane_used(body.planes.size(), 0);
  std::vector<char> cylinder_used(body.cylinders.size(), 0);
  std::vector<char> cone_used(body.cones.size(), 0);
  for (const topo::Face& face : body.faces) {
    if (!face.alive)
      continue;
    if (face.surface.kind == topo::SurfaceKind::plane)
      plane_used[face.surface.index] = 1;
    else if (face.surface.kind == topo::SurfaceKind::cylinder)
      cylinder_used[face.surface.index] = 1;
    else if (face.surface.kind == topo::SurfaceKind::cone)
      cone_used[face.surface.index] = 1;
  }
  std::vector<int> plane_id(body.planes.size(), 0);
  std::vector<int> cylinder_id(body.cylinders.size(), 0);
  std::vector<int> cone_id(body.cones.size(), 0);
  for (std::size_t i = 0; i < body.planes.size(); ++i) {
    if (plane_used[i])
      plane_id[i] = step_plane(file, body.planes[i]);
  }
  for (std::size_t i = 0; i < body.cylinders.size(); ++i) {
    if (cylinder_used[i])
      cylinder_id[i] = step_cylinder(file, body.cylinders[i]);
  }
  for (std::size_t i = 0; i < body.cones.size(); ++i) {
    if (cone_used[i])
      cone_id[i] = step_cone(file, body.cones[i]);
  }

  std::vector<std::string> face_refs;
  for (std::size_t f = 0; f < body.faces.size(); ++f) {
    const topo::Face& face = body.faces[f];
    if (!face.alive)
      continue;
    std::vector<std::string> bound_refs;
    std::size_t loop_number = 0;
    for (topo::LoopId loop = face.first_loop; loop.valid(); loop = body.loops[loop.index].next) {
      const topo::Loop& lp = body.loops[loop.index];
      std::vector<std::string> edge_refs;
      const topo::CoedgeId first = lp.first;
      if (first.valid()) {
        topo::CoedgeId coedge = first;
        for (;;) {
          const topo::Coedge& ce = body.coedges[coedge.index];
          const int oe = step_add(file, std::string("ORIENTED_EDGE('',*,*,") +
                                            step_ref(ids.edges[ce.edge.index]) +
                                            (ce.reversed ? ",.F.)" : ",.T.)"));
          edge_refs.push_back(step_ref(oe));
          coedge = ce.next;
          if (coedge == first)
            break;
        }
      }
      const int lp_id = step_add(file, "EDGE_LOOP(''," + step_list(edge_refs) + ")");
      const int bound_id = step_add(file, std::string(loop_number == 0 ? "FACE_OUTER_BOUND('',"
                                                                       : "FACE_BOUND('',") +
                                               step_ref(lp_id) + ",.T.)");
      bound_refs.push_back(step_ref(bound_id));
      ++loop_number;
    }
    const int surface = face.surface.kind == topo::SurfaceKind::plane
                            ? plane_id[face.surface.index]
                            : (face.surface.kind == topo::SurfaceKind::cylinder
                                   ? cylinder_id[face.surface.index]
                                   : cone_id[face.surface.index]);
    const int face_id = step_add(file, "ADVANCED_FACE(" + step_string(names[f]) + "," +
                                           step_list(bound_refs) + "," + step_ref(surface) +
                                           (face.reversed ? ",.F.)" : ",.T.)"));
    face_refs.push_back(step_ref(face_id));
  }

  const int shell_id = step_add(file, "CLOSED_SHELL(''," + step_list(face_refs) + ")");
  return step_add(file, "MANIFOLD_SOLID_BREP(" + step_string(part_name) + "," + step_ref(shell_id) + ")");
}

// Writes the whole B-rep of body into file, refusing what phase 1 cannot write. In: file, appended to;
// body, read only; names[f] the name of face f; part_name the MANIFOLD_SOLID_BREP name. Out: the check
// and the solid's number; when check.error is not none the file is unchanged and the solid is 0.
inline StepBrep step_brep(StepFile& file, const topo::Body& body, std::span<const std::string> names,
                          std::string_view part_name) {
  StepBrepCheck check = step_brep_check(body);
  if (check.error != StepBrepError::none)
    return {check, 0};
  StepBrepIds ids = step_brep_edges(file, body);
  return {check, step_brep_faces(file, body, ids, names, part_name)};
}

} // namespace cad::io
