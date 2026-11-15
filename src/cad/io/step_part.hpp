// step_part.hpp — the whole AP242 file of one named part: the product structure, units and
// representation context another CAD tool needs to open the solid as a part, around the B-rep that
// step_brep writes (docs/algorithms/step.md, "Product structure, units and context").
//
// Why the wrapping is needed. A solid alone is not a part another tool opens: AP242 puts it under a
// product, the product's definition and the shape that represents it. What is written here is the
// minimal product structure the major readers accept. One line on what each instance is for:
//   APPLICATION_CONTEXT — the registered context the protocol definition names;
//   APPLICATION_PROTOCOL_DEFINITION — the protocol and edition the file is written in (AP242, 2011);
//   PRODUCT_CONTEXT — the context the product's name lives in ('mechanical');
//   PRODUCT — the part itself, named with the part name;
//   PRODUCT_RELATED_PRODUCT_CATEGORY — states that the product is categorized 'part';
//   PRODUCT_DEFINITION_FORMATION — the formation (version) of the product, the only one here;
//   PRODUCT_DEFINITION_CONTEXT — the lifecycle context of the definition ('design');
//   PRODUCT_DEFINITION — the product as defined in that formation and context;
//   PRODUCT_DEFINITION_SHAPE — joins the definition to its shape;
//   the three unit complex instances — millimetre, radian and steradian;
//   UNCERTAINTY_MEASURE_WITH_UNIT — the body tolerance as the file's uncertainty;
//   the representation context complex instance — the 3D context holding those units and uncertainty;
//   the world placement — at the origin along +Z with reference direction +X, which readers take as
//     the part's coordinate system;
//   ADVANCED_BREP_SHAPE_REPRESENTATION — the representation holding the solid and the world
//     placement;
//   SHAPE_DEFINITION_REPRESENTATION — joins the definition shape to that representation.
// The parenthesized lines are complex instances: instances of several entity types at once, the
// entity types in alphabetical order as Part 21 requires.
//
// Units. The unit is millimetres because they are the kernel's only unit (D-002), so no coordinate
// is converted. The uncertainty is the body tolerance: what the kernel treats as the same point.
//
// Determinism. The same body, names, part name and version give the same bytes: the instances are
// added in a fixed order, step_file_text fixes the time stamp, and every real goes through step_real
// (D-004).
//
// A refused body gives the check and empty text: the check runs first and nothing is written.
//
// Cost: the wrapping is a fixed number of instances, so the cost is step_brep's — linear in the
// body. Thread safety: body and names are read only and the StepFile is local, so calls from several
// threads are safe.
#pragma once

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

// The result of step_part_text: the check, and the whole file text (empty when refused).
struct StepPart {
  StepBrepCheck check;
  std::string text;
};

// Writes the whole STEP file of body as the part named part_name. Precondition:
// names.size() == body.faces.size(). In: body, read only, so it can be shared between threads;
// names[f] the name of face f; part_name the part name, also the file name; version the library
// version for the header (the caller passes cad::core::version()). First step_brep_check(body): when
// it refuses, the result is {check, ""} and nothing is written. Otherwise a new StepFile gets, in
// order: the product structure instances, the unit and representation context instances, the B-rep
// from step_brep, the world placement of geom::Plane{} (the XY plane through the origin), the
// ADVANCED_BREP_SHAPE_REPRESENTATION of the solid and that placement with the result, and the
// SHAPE_DEFINITION_REPRESENTATION joining it to the definition shape; the result is
// {check, step_file_text(file, part_name, version)}.
inline StepPart step_part_text(const topo::Body& body, std::span<const std::string> names,
                               std::string_view part_name, std::string_view version) {
  StepBrepCheck check = step_brep_check(body);
  if (check.error != StepBrepError::none)
    return {check, ""};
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

  // Units: millimetre, radian, steradian, and the uncertainty from the body tolerance.
  const int mm = step_add(file, "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
  const int rad = step_add(file, "(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
  const int sr = step_add(file, "(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
  const int unc = step_add(file,
                           "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(" +
                               step_real(body.tol) + ")," + step_ref(mm) +
                               ",'distance_accuracy_value','confusion accuracy')");
  const int gc = step_add(
      file,
      "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((" +
          step_ref(unc) + ")) GLOBAL_UNIT_ASSIGNED_CONTEXT((" + step_ref(mm) + "," +
          step_ref(rad) + "," + step_ref(sr) +
          ")) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))");
  // The B-rep, the world placement and the shape representation joining them.
  StepBrep b = step_brep(file, body, names, part_name);
  const int world = step_placement(file, geom::Plane{});
  const int rep = step_add(file,
                           "ADVANCED_BREP_SHAPE_REPRESENTATION(" + n + ",(" + step_ref(b.solid) +
                               "," + step_ref(world) + ")," + step_ref(gc) + ")");
  step_add(file, "SHAPE_DEFINITION_REPRESENTATION(" + step_ref(pds) + "," + step_ref(rep) + ")");
  return {check, step_file_text(file, part_name, version)};
}

} // namespace cad::io
