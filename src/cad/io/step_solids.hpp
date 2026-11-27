// step_solids.hpp — the whole AP242 file of one product holding several solids: the same product
// structure, units and representation context step_part.hpp writes around one solid, around one
// solid per entry of a caller's list (docs/algorithms/step.md, "Product structure, units and
// context"). The solids are already in the coordinates they are written in; nothing here moves them.
//
// How a solids file differs from a part file — seven differences, and everything else is exactly
// step_part_text:
//   1. with no solids the result is the default StepSolids: check {none, 0} and empty text;
//   2. every body is checked with step_brep_check in list order before anything is written, and the
//      first body that is refused ends the call with that check, the index of that solid and empty
//      text;
//   3. the uncertainty is the largest body tolerance of the solids, not one body's tolerance;
//   4. step_brep is called once per solid, in order, each under its own name rather than the part
//      name, and each returned solid number is kept;
//   5. the world placement is added after the last solid;
//   6. the ADVANCED_BREP_SHAPE_REPRESENTATION lists every solid in order, then the world placement;
//   7. everything else — every product, unit and context instance, their order, the part name as the
//      representation name, and step_file_text — is exactly step_part_text's.
// So one solid named the same as the part name gives the text step_part_text gives, byte for byte.
//
// Why one product with several solids, and not one product per instance: this is the flat export of
// D-046. Every receiving system reads it, and it needs no assembly entities the writer does not have.
// Why each solid carries its own name: a person can tell the solids apart in the receiving system.
// Why the uncertainty is the largest tolerance: the file states one value, and the loosest body is
// the honest one. Why all bodies are checked before anything is written, and the first refused one
// reported with its index: the caller can name the instance.
//
// Determinism. The same solids in the same order, part name and version give the same bytes: the
// instances are added in a fixed order, step_file_text fixes the time stamp, and every real goes
// through step_real (D-004).
//
// Cost: the wrapping is a fixed number of instances, so the cost is step_brep's over every body —
// linear in the bodies. Thread safety: solids, part_name and version are read only and the StepFile
// is local, so calls from several threads are safe.
//
// Includes: <cstddef> for std::size_t, <span>, <string> and <string_view> for the arguments,
// cad/geom/plane.hpp for the world placement, cad/io/step_brep.hpp for step_brep and its check,
// cad/io/step_file.hpp for StepFile and step_placement, cad/io/step_geometry.hpp for step_real,
// cad/io/step_text.hpp for step_add, step_ref, step_string and step_file_text, and
// cad/topo/body.hpp for topo::Body.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>

#include "cad/geom/plane.hpp"
#include "cad/io/step_brep.hpp"
#include "cad/io/step_file.hpp"
#include "cad/io/step_geometry.hpp"
#include "cad/io/step_text.hpp"
#include "cad/topo/body.hpp"

namespace cad::io {

// One solid of the file: the body to write, its face names and the name the solid gets in the file.
struct StepSolid {
  const topo::Body* body = nullptr;   // not owned; never null (precondition)
  std::span<const std::string> names; // the body's face names, as step_brep takes them
  std::string name;                   // the solid's own name in the file (the instance's name)
};

// The result of step_solids_text: the check of the first refused solid, which solid that was, and
// the whole file text (empty when a solid is refused or when there are no solids).
struct StepSolids {
  StepBrepCheck check;    // {none, 0} unless a body was refused
  std::size_t solid = 0;  // which solid was refused (index into `solids`); 0 otherwise
  std::string text;       // the whole file; empty when refused or when there are no solids
};

// Writes the whole STEP file of every solid in solids under the product named part_name.
// Precondition: no body pointer is null and names.size() == body->faces.size() for every entry.
// In: solids, read only, so it can be shared between threads; names the face names of that body;
// name the name that solid gets in the file; part_name the product name, also the file name;
// version the library version for the header (the caller passes cad::core::version()).
// With no solids the result is the default StepSolids. Otherwise step_brep_check runs on every body
// in order first: the first refusal gives {that check, its index, ""} and nothing is written. With
// none refused a new StepFile gets, in order: the product structure instances, the unit and
// representation context instances with the largest body tolerance as the uncertainty, the B-rep of
// each solid under its own name, the world placement of geom::Plane{} (the XY plane through the
// origin), the ADVANCED_BREP_SHAPE_REPRESENTATION of every solid in order and that placement with
// the result, and the SHAPE_DEFINITION_REPRESENTATION joining it to the definition shape; the result
// is {check, step_file_text(file, part_name, version)}.
inline StepSolids step_solids_text(std::span<const StepSolid> solids, std::string_view part_name,
                                   std::string_view version) {
  if (solids.empty())
    return {};
  for (std::size_t i = 0; i < solids.size(); ++i) {
    StepBrepCheck refused = step_brep_check(*solids[i].body);
    if (refused.error != StepBrepError::none)
      return {refused, i, ""};
  }
  double tol = solids[0].body->tol;
  for (std::size_t i = 1; i < solids.size(); ++i)
    if (solids[i].body->tol > tol)
      tol = solids[i].body->tol;

  const std::string n = step_string(part_name);
  StepFile file;
  // Product structure: the context, the product, its category, formation and definition.
  const int ctx = step_add(file, "APPLICATION_CONTEXT('managed model based 3d engineering')");
  step_add(file, "APPLICATION_PROTOCOL_DEFINITION('international standard',"
                 "'ap242_managed_model_based_3d_engineering',2011," +
                     step_ref(ctx) + ")");
  const int pc = step_add(file, "PRODUCT_CONTEXT(''," + step_ref(ctx) + ",'mechanical')");
  const int prod = step_add(file, "PRODUCT(" + n + "," + n + ",'',(" + step_ref(pc) + "))");
  step_add(file, "PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(" + step_ref(prod) + "))");
  const int form = step_add(file, "PRODUCT_DEFINITION_FORMATION('',''," + step_ref(prod) + ")");
  const int pdc = step_add(file,
                           "PRODUCT_DEFINITION_CONTEXT('part definition'," + step_ref(ctx) +
                               ",'design')");
  const int pd = step_add(file,
                          "PRODUCT_DEFINITION('design',''," + step_ref(form) + "," +
                              step_ref(pdc) + ")");
  const int pds = step_add(file, "PRODUCT_DEFINITION_SHAPE('',''," + step_ref(pd) + ")");

  // Units: millimetre, radian, steradian, and the uncertainty from the largest body tolerance.
  const int mm = step_add(file, "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
  const int rad = step_add(file, "(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
  const int sr = step_add(file, "(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
  const int unc = step_add(file,
                           "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(" + step_real(tol) + ")," +
                               step_ref(mm) +
                               ",'distance_accuracy_value','confusion accuracy')");
  const int gc = step_add(
      file,
      "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((" +
          step_ref(unc) + ")) GLOBAL_UNIT_ASSIGNED_CONTEXT((" + step_ref(mm) + "," +
          step_ref(rad) + "," + step_ref(sr) +
          ")) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))");
  // The B-rep of every solid under its own name, then the world placement, then the shape
  // representation joining them all.
  std::string solid_refs;
  for (const StepSolid& s : solids) {
    StepBrep b = step_brep(file, *s.body, s.names, s.name);
    if (!solid_refs.empty())
      solid_refs += ",";
    solid_refs += step_ref(b.solid);
  }
  const int world = step_placement(file, geom::Plane{});
  const int rep = step_add(file,
                           "ADVANCED_BREP_SHAPE_REPRESENTATION(" + n + ",(" + solid_refs + "," +
                               step_ref(world) + ")," + step_ref(gc) + ")");
  step_add(file, "SHAPE_DEFINITION_REPRESENTATION(" + step_ref(pds) + "," + step_ref(rep) + ")");
  return {{}, 0, step_file_text(file, part_name, version)};
}

} // namespace cad::io
