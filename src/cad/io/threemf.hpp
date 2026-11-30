// threemf.hpp — the 3MF writer of cad::io: threemf_model, the text of the model part, and threemf,
// the bytes of a .3mf file, both for a cad::mesh::TriMesh (SPEC §11.1 export).
//
// What 3MF is. 3MF is the triangle-mesh exchange format of the 3MF Consortium: a ZIP package
// (cad/io/zip.hpp) holding a content-types part, a relationships part and one XML model part. This
// header writes the core specification's minimum: one mesh object, one build item, millimetres.
//
// Why 3MF as well as STL. STL repeats every corner once per triangle; 3MF stores each point once
// and lets triangles refer to it by index, so a shared point is stored once. STL states no unit; a
// 3MF model part declares its unit in the model element. A 3MF model object requires a closed mesh,
// and the mesh of mesh_polyhedron — the surface of a solid body — is closed, so it meets that
// requirement. Inside the package the model is XML text, so like the project's own files it reads
// and diffs in a text editor.
//
// The package, three parts in this order:
//   "[Content_Types].xml" — the fixed kThreeMfContentTypes;
//   "_rels/.rels"         — the fixed kThreeMfRels;
//   "3D/3dmodel.model"    — threemf_model(m).
// Why these three. A ZIP archive on its own says nothing about what its files mean. The OPC package
// format 3MF builds on separates that knowledge into two fixed parts: the content types map file
// extensions to content types (a ".model" file is a 3MF model part), and the relationships part is
// how a reader finds the model part — it names "/3D/3dmodel.model" as the package's 3D model, so a
// reader needs no hard-coded path. "[Content_Types].xml" comes first in the archive because that is
// where the 3MF specification puts it: it is the part a reader must read before it can interpret any
// other, and it is required to be the archive's first entry.
//
// The model text, line by line (threemf_model writes exactly these lines, each ending in "\n"; the
// leading spaces are one per nesting level and the example below shows them):
//
//   <?xml version="1.0" encoding="UTF-8"?>          the XML declaration every part starts with
//   <model unit="millimeter" ...>                   the document element, declaring the unit
//    <resources>                                    the part holding the reusable definitions
//     <object id="1" type="model">                  the one object, a model (not a support etc.)
//      <mesh>                                       the object's geometry is a triangle mesh
//       <vertices>                                  the points, each stored once
//        <vertex x="X" y="Y" z="Z"/>                one line per point of m, in order
//       </vertices>
//       <triangles>                                 the triangles
//        <triangle v1="A" v2="B" v3="C"/>           one line per triangle of m, in order, naming
//                                                   its three corners by index into the vertices
//       </triangles>
//      </mesh>
//     </object>
//    </resources>
//    <build>                                        what the printed model contains
//     <item objectid="1"/>                          the one build item: object 1, untransformed
//    </build>
//   </model>
//
// Why the indentation. The package could carry the same model on one line — XML ignores whitespace
// between elements — but an indented part opens and diffs as written, which is the point of a
// text-based format for this project (the same reason stl_ascii exists).
//
// Why the unit is millimetre. Millimetre is the project's unit (SPEC §1, "units mm"), and the
// default unit of a 3MF file is also millimetre; the model element states it explicitly anyway,
// because a file that only relies on the default can be misread.
//
// Why numbers are doubles in the shortest round-trip text. 3MF numbers are decimal text (the XML
// schema type ST_Number), not float32 as in binary STL, so a coordinate can keep all of its double
// precision here. X, Y and Z are the characters std::to_chars(first, last, value) writes with no
// format or precision argument: the shortest text that reads back as exactly that double (0.1 ->
// "0.1", 1e20 -> "1e+20", -0.0 -> "-0", 2.0 -> "2"). The text is therefore fixed by the value alone
// (D-004), loses nothing, and — because a non-finite value would need characters ST_Number does not
// allow — only finite coordinates can be written (see the errors). A, B and C are the uint32 indices
// in decimal, written the same way.
//
// Why every point is written, whether or not a triangle uses it. The vertices element lists the
// mesh's points, and the mesh is defined by m.points and m.tris as given: dropping an unused point
// would be a repair of the input this writer does not promise, and it would shift every later index.
//
// The errors. m with no triangles is refused: an empty mesh is not a valid 3MF model object. A
// non-finite coordinate (std::isfinite false) anywhere in m.points is refused: it has no ST_Number
// text, and every point is written, so a non-finite point no triangle uses is refused too. Both are
// checked before any text is built, and the caller gets std::nullopt. Index validity is a
// precondition, not a check (mesh_polyhedron's output satisfies it).
//
// What is not written yet: colours, materials and other object properties, more than one object,
// build transforms (the build item places object 1 at the identity), and metadata.
//
// Why the helpers live in cad::io::threemf_detail. cad/io/stl.hpp declares helpers in
// cad::io::detail and cad/io/zip.hpp in cad::io::zip_detail; a translation unit that includes all
// three headers must compile, so this header opens its own namespace too.
//
// Cost: threemf_model is O(m.points.size() + m.tris.size()) characters built into one string that
// grows as it is written; threemf adds the O(package bytes) of zip_deflate and its duplicate-name
// check over three fixed names.
//
// Why the package is zip_deflate's (D-062 point 3). A 3MF model part is XML text, which deflate
// shrinks, so the file is smaller than the same three parts stored. zip_deflate deflates an entry
// with deflate_fixed when that is shorter and stores it otherwise, so the two small fixed parts are
// stored when deflating them would not make them shorter. The bytes stay reproducible (D-004):
// zip_deflate's rule and deflate_fixed's output are fixed.
//
// Thread safety: both read m only and keep no state, so concurrent calls on one const TriMesh are
// safe.
//
// Only <array>, <charconv>, <cmath>, <cstddef>, <cstdint>, <optional>, <span>, <string>,
// <string_view>, <vector>, cad/io/zip.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/zip.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

// The [Content_Types].xml part of every file this writer produces, exactly: one line of XML naming
// the content types of the ".rels" and ".model" extensions, then "\n".
inline constexpr std::string_view kThreeMfContentTypes =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
    "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
    "<Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>"
    "</Types>\n";

// The _rels/.rels part of every file this writer produces, exactly: one line of XML naming
// "/3D/3dmodel.model" as the package's 3D model, then "\n".
inline constexpr std::string_view kThreeMfRels =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
    "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" "
    "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>"
    "</Relationships>\n";

namespace threemf_detail {

// Appends x to out as the characters std::to_chars writes for the double with no format or precision
// argument: the shortest text that reads back as exactly that double (0.1 -> "0.1", 1e20 -> "1e+20",
// -0.0 -> "-0", 2.0 -> "2"). Such a text has at most 17 significant digits, so 64 characters cannot
// overflow. x is assumed finite; threemf_model checks that before calling.
inline void push_double_text(std::string& out, double x) {
  char buf[64];
  const std::to_chars_result res = std::to_chars(buf, buf + 64, x);
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
}

// Appends v to out in decimal, the characters std::to_chars writes for the uint32. Ten digits
// maximum, so 16 characters cannot overflow.
inline void push_u32_text(std::string& out, std::uint32_t v) {
  char buf[16];
  const std::to_chars_result res = std::to_chars(buf, buf + 16, v);
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
}

// The bytes of s, in order, as a vector.
inline std::vector<std::uint8_t> bytes_of(std::string_view s) {
  std::vector<std::uint8_t> out;
  out.reserve(s.size());
  for (const char c : s) {
    out.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(c)));
  }
  return out;
}

}  // namespace threemf_detail

// The text of the 3D/3dmodel.model part of m.
// In: m, a triangle mesh; every index in m.tris must be < m.points.size() (mesh_polyhedron's output
//   satisfies it) — indices are used, not checked. Reads m only.
// Out: the indented XML lines of the file header, one object holding m's vertices (every point, in
//   order) and triangles (in order), and a build item referencing that object; coordinates in the
//   shortest round-trip text of their double, indices in decimal. Or std::nullopt when m has no
//   triangles or any coordinate of any point is not finite (std::isfinite false).
// Cost: O(m.points.size() + m.tris.size()) characters; the result is one string.
// Thread safety: reads m only.
inline std::optional<std::string> threemf_model(const cad::mesh::TriMesh& m) {
  if (m.tris.empty()) {
    return std::nullopt;
  }
  for (const cad::math::Point3& p : m.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      return std::nullopt;
    }
  }
  std::string out;
  out += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  out += "<model unit=\"millimeter\" xml:lang=\"en-US\" "
         "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n";
  out += " <resources>\n  <object id=\"1\" type=\"model\">\n   <mesh>\n    <vertices>\n";
  for (const cad::math::Point3& p : m.points) {
    out += "     <vertex x=\"";
    threemf_detail::push_double_text(out, p.x);
    out += "\" y=\"";
    threemf_detail::push_double_text(out, p.y);
    out += "\" z=\"";
    threemf_detail::push_double_text(out, p.z);
    out += "\"/>\n";
  }
  out += "    </vertices>\n    <triangles>\n";
  for (const std::array<std::uint32_t, 3>& t : m.tris) {
    out += "     <triangle v1=\"";
    threemf_detail::push_u32_text(out, t[0]);
    out += "\" v2=\"";
    threemf_detail::push_u32_text(out, t[1]);
    out += "\" v3=\"";
    threemf_detail::push_u32_text(out, t[2]);
    out += "\"/>\n";
  }
  out += "    </triangles>\n   </mesh>\n  </object>\n </resources>\n";
  out += " <build>\n  <item objectid=\"1\"/>\n </build>\n</model>\n";
  return out;
}

// The bytes of a .3mf file for m: the zip_deflate (cad/io/zip.hpp) of three entries, in this
// order: "[Content_Types].xml" with the bytes of kThreeMfContentTypes, "_rels/.rels" with the bytes
// of kThreeMfRels, "3D/3dmodel.model" with the bytes of threemf_model(m) — each entry deflated with
// deflate_fixed when that is shorter, else stored (see the file header for why D-062 chose this).
// In: m, the same mesh and the same precondition as threemf_model. Reads m only.
// Out: the archive bytes, or std::nullopt when threemf_model returns std::nullopt (no triangles, a
//   non-finite coordinate) or zip_deflate does (a package over 0xFFFFFFFF bytes).
// Cost: O(points + triangles) plus the copy of the three parts into the archive.
// Thread safety: reads m only.
inline std::optional<std::vector<std::uint8_t>> threemf(const cad::mesh::TriMesh& m) {
  const std::optional<std::string> model = threemf_model(m);
  if (!model.has_value()) {
    return std::nullopt;
  }
  const std::vector<ZipEntry> entries{
      ZipEntry{"[Content_Types].xml", threemf_detail::bytes_of(kThreeMfContentTypes)},
      ZipEntry{"_rels/.rels", threemf_detail::bytes_of(kThreeMfRels)},
      ZipEntry{"3D/3dmodel.model", threemf_detail::bytes_of(*model)},
  };
  return zip_deflate(std::span<const ZipEntry>(entries.data(), entries.size()));
}

}  // namespace cad::io
