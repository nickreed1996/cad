// The bytes of a DXF export: the text of an ASCII DXF R12 file holding 2D LINE, CIRCLE and ARC
// entities (docs/algorithms/dxf.md). The next task fills the entities from a named face; this file
// only writes them.
//
// Why R12 (AC1009): every DXF reader opens it and it needs no handles, tables or object section.
// Key rules:
// - A group is a code/value pair on two lines, the code right-aligned in 3 characters as DXF
//   writers do.
// - $INSUNITS 4 = millimetres, the kernel's unit. Readers that do not know the variable ignore it.
// - Every entity is on layer "0"; group codes 30 and 31 are 0 because the profile is 2D.
// - Reals are in fixed notation with the fewest digits that read back as the same double
//   (std::to_chars), because some DXF readers do not take exponents. -0 is written "0".
// - The comment carries what the profile is (face and part) since R12 layer names cannot hold face
//   names. Line breaks become spaces so it stays one value.
// - Same entities, same bytes (D-004).

#pragma once

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace cad::io {

// Which DXF entity a DxfEntity is: a LINE, a CIRCLE or an ARC.
enum class DxfKind : std::uint8_t { line, circle, arc };

// One 2D entity, in the file's unit (millimetres).
// line: (x0, y0) to (x1, y1). circle: centre (x0, y0), radius. arc: centre (x0, y0), radius,
// counter-clockwise from start_deg to end_deg (degrees). Unused fields are ignored.
struct DxfEntity {
  DxfKind kind = DxfKind::line;
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
  double radius = 0.0;
  double start_deg = 0.0;
  double end_deg = 0.0;
};

// The DXF text of one finite double: "0" for zero (the test !(x < 0.0) && !(x > 0.0) covers -0.0),
// otherwise the characters std::to_chars writes in fixed format with no precision argument, the
// fewest digits that read back as x and never an exponent. Precondition: x is finite; a 512-byte
// buffer holds any finite double in fixed form. Pure, so the same double always gives the same
// bytes.
inline std::string dxf_real(double x);

namespace detail {

// Appends one group: the code right-aligned in 3 characters (code 0 gives "  0", 10 gives " 10",
// 999 gives "999"), a newline, the value, a newline. Precondition: 0 <= code <= 999.
inline void push_group(std::string& out, int code, std::string_view value);

}  // namespace detail

// The whole DXF file: the 999 comment, a HEADER section (AC1009, $INSUNITS 4), and an ENTITIES
// section holding the entities in the order given, one group per line: a LINE gets 10/20/30 and
// 11/21/31, a CIRCLE 10/20/30 and 40, an ARC 10/20/30, 40 and the angles 50/51; each entity starts
// with its name in group 0 and its layer "0" in group 8. Every number is dxf_real of the value.
// Every '\n' and '\r' in comment is replaced by a space so the comment stays one value. The file
// starts "999\n<comment'>\n  0\nSECTION\n" and ends "  0\nENDSEC\n  0\nEOF\n". Cost is linear in
// the number of entities. Pure function: safe to call from several threads.
inline std::string dxf_text(std::span<const DxfEntity> entities, std::string_view comment);

// --- definitions of the above ---

inline std::string dxf_real(double x) {
  if (!(x < 0.0) && !(x > 0.0)) {
    return std::string("0");
  }
  char buf[512];
  const std::to_chars_result res = std::to_chars(buf, buf + 512, x, std::chars_format::fixed);
  return std::string(buf, res.ptr);
}

namespace detail {

inline void push_group(std::string& out, int code, std::string_view value) {
  char buf[16];
  const std::to_chars_result res = std::to_chars(buf, buf + 16, code);
  const std::size_t digits = static_cast<std::size_t>(res.ptr - buf);
  for (std::size_t i = digits; i < 3u; ++i) {
    out.push_back(' ');
  }
  out.append(buf, digits);
  out.push_back('\n');
  out.append(value);
  out.push_back('\n');
}

}  // namespace detail

inline std::string dxf_text(std::span<const DxfEntity> entities, std::string_view comment) {
  std::string one_line;
  one_line.reserve(comment.size());
  for (const char c : comment) {
    one_line.push_back((c == '\n' || c == '\r') ? ' ' : c);
  }

  std::string out;
  detail::push_group(out, 999, one_line);
  detail::push_group(out, 0, "SECTION");
  detail::push_group(out, 2, "HEADER");
  detail::push_group(out, 9, "$ACADVER");
  detail::push_group(out, 1, "AC1009");
  detail::push_group(out, 9, "$INSUNITS");
  detail::push_group(out, 70, "4");
  detail::push_group(out, 0, "ENDSEC");
  detail::push_group(out, 0, "SECTION");
  detail::push_group(out, 2, "ENTITIES");

  for (const DxfEntity& e : entities) {
    switch (e.kind) {
    case DxfKind::line:
      detail::push_group(out, 0, "LINE");
      detail::push_group(out, 8, "0");
      detail::push_group(out, 10, dxf_real(e.x0));
      detail::push_group(out, 20, dxf_real(e.y0));
      detail::push_group(out, 30, dxf_real(0.0));
      detail::push_group(out, 11, dxf_real(e.x1));
      detail::push_group(out, 21, dxf_real(e.y1));
      detail::push_group(out, 31, dxf_real(0.0));
      break;
    case DxfKind::circle:
      detail::push_group(out, 0, "CIRCLE");
      detail::push_group(out, 8, "0");
      detail::push_group(out, 10, dxf_real(e.x0));
      detail::push_group(out, 20, dxf_real(e.y0));
      detail::push_group(out, 30, dxf_real(0.0));
      detail::push_group(out, 40, dxf_real(e.radius));
      break;
    case DxfKind::arc:
      detail::push_group(out, 0, "ARC");
      detail::push_group(out, 8, "0");
      detail::push_group(out, 10, dxf_real(e.x0));
      detail::push_group(out, 20, dxf_real(e.y0));
      detail::push_group(out, 30, dxf_real(0.0));
      detail::push_group(out, 40, dxf_real(e.radius));
      detail::push_group(out, 50, dxf_real(e.start_deg));
      detail::push_group(out, 51, dxf_real(e.end_deg));
      break;
    }
  }

  detail::push_group(out, 0, "ENDSEC");
  detail::push_group(out, 0, "EOF");
  return out;
}

}  // namespace cad::io
