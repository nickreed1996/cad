// cad.cpp — implements the public C API declared in include/cad/cad.h (SPEC §10 "C API", D-002,
// docs/algorithms/c_api.md). This is the only place that translates between C and the C++ kernel: it owns
// the opaque cad_part, turns kernel values into status codes and caller-owned buffers, and never lets an
// exception cross (the kernel returns expected failures as values).
//
// Layering: cad/api is rank 8 (docs/architecture.md). It uses core, lang, model, mesh and io, all lower,
// and never cli (rank 9): the build error line and the part mesh were moved down to model and mesh (T-189)
// so the API can share them with the CLI.
//
// Determinism (D-004): every result comes straight from the same functions the CLI calls for one part —
// model/build_report.hpp for the build and its message, mesh/part_mesh.hpp for the mesh, io/step_part.hpp
// and the mesh writers for the bytes — so the same source gives the same part, names, volume and bytes.
#include "cad/cad.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "cad/core/version.hpp"
#include "cad/io/obj.hpp"
#include "cad/io/step_part.hpp"
#include "cad/io/stl.hpp"
#include "cad/io/threemf.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"

// One built part: the name from its own statement and the state build_part produced. Strings the API
// hands out point in here, which is why they stay valid until cad_part_free.
struct cad_part {
  std::string name;
  cad::model::PartState state;
};

namespace {

// Writes text into the caller's error buffer: message must not be NULL and capacity must be > 0, or
// nothing is written. One trailing '\n' is dropped (kernel messages carry one, the API's do not) and the
// rest is truncated to capacity - 1 bytes, so the result is always NUL-terminated.
void set_message(char* message, std::size_t capacity, std::string_view text) {
  if (message == nullptr || capacity == 0)
    return;
  if (!text.empty() && text.back() == '\n')
    text.remove_suffix(1);
  const std::size_t n = text.size() < capacity - 1 ? text.size() : capacity - 1;
  std::memcpy(message, text.data(), n);
  message[n] = '\0';
}

// The location prefix of a parse or not-a-part message: file_name + ":" + line + ":" + column +
// ": error: ". The two numbers are the statement or diagnostic's own position.
std::string located(std::string_view file_name, std::uint32_t line, std::uint32_t column,
                    std::string_view what) {
  return std::string(file_name) + ":" + std::to_string(line) + ":" + std::to_string(column) +
         ": error: " + std::string(what);
}

// The bytes of text, for the export of a text format. char → unsigned char with no sign change.
std::vector<unsigned char> bytes_of(const std::string& text) {
  std::vector<unsigned char> out(text.size());
  if (!text.empty())
    std::memcpy(out.data(), text.data(), text.size());
  return out;
}

}  // namespace

extern "C" {

// The library version. cad::core::version() is a view of a static string literal, so its characters are
// already NUL-terminated and the pointer stays valid forever.
const char* cad_version(void) { return cad::core::version().data(); }

// Builds the part in source. See the header for the arguments and what each status means. A NULL source
// is allowed only with length 0, which then parses as an empty file (a parse error).
cad_status cad_part_build(const char* source, size_t length, const char* file_name, cad_part** out,
                          char* message, size_t capacity) {
  if (out == nullptr || file_name == nullptr || (source == nullptr && length > 0))
    return CAD_BAD_ARGUMENT;
  *out = nullptr;
  const std::string_view text(source != nullptr ? source : "", length);

  std::vector<cad::lang::Token> tokens = cad::lang::tokenize(text);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diagnostics;
  if (!cad::lang::parse_file(tokens, tree, diagnostics)) {
    const cad::lang::Diagnostic& d = diagnostics.front();
    set_message(message, capacity, located(file_name, d.line, d.column, d.message));
    return CAD_PARSE_ERROR;
  }

  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    set_message(message, capacity,
                located(file_name, root.line, root.column,
                        "not a part: the C API builds `part` files"));
    return CAD_NOT_A_PART;
  }

  const cad::model::BuildResult b =
      cad::model::build_part(tree, tree.root, cad::model::kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    set_message(message, capacity, cad::model::build_error_line(tree, b, file_name));
    return CAD_BUILD_ERROR;
  }

  *out = new cad_part{std::string(cad::model::detail::stmt_arg_text(tree, tree.root, 0)),
                      std::move(b.state)};
  return CAD_OK;
}

// Releases a part. NULL does nothing.
void cad_part_free(cad_part* part) { delete part; }

// The part's name, or NULL for a NULL part. Owned by the part.
const char* cad_part_name(const cad_part* part) {
  if (part == nullptr)
    return nullptr;
  return part->name.c_str();
}

// The face count, 0 for a NULL part.
size_t cad_part_face_count(const cad_part* part) {
  if (part == nullptr)
    return 0;
  return part->state.names.size();
}

// The name of face index, NULL for a NULL part or an index past the last face. Owned by the part.
const char* cad_part_face_name(const cad_part* part, size_t index) {
  if (part == nullptr || index >= part->state.names.size())
    return nullptr;
  return part->state.names[index].c_str();
}

// The volume of the part's mesh (mm^3). See the header for the statuses.
cad_status cad_part_volume(const cad_part* part, double* volume) {
  if (part == nullptr || volume == nullptr)
    return CAD_BAD_ARGUMENT;
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(part->state.body);
  if (!pm.ok)
    return CAD_MESH_ERROR;
  *volume = cad::mesh::mesh_volume(pm.mesh);
  return CAD_OK;
}

// Exports the part. See the header for the buffer protocol and the statuses. A NULL buffer is a size
// query; the bytes are always produced, so CAD_BUFFER_TOO_SMALL still reports the needed *size.
cad_status cad_part_export(const cad_part* part, cad_format format, unsigned char* buffer,
                           size_t capacity, size_t* size) {
  if (part == nullptr || size == nullptr)
    return CAD_BAD_ARGUMENT;
  const int kind = static_cast<int>(format);
  if (kind != CAD_FORMAT_STEP && kind != CAD_FORMAT_STL && kind != CAD_FORMAT_3MF &&
      kind != CAD_FORMAT_OBJ)
    return CAD_BAD_ARGUMENT;

  std::vector<unsigned char> bytes;
  if (kind == CAD_FORMAT_STEP) {
    const cad::io::StepPart sp = cad::io::step_part_text(
        part->state.body, part->state.names, part->name, cad::core::version());
    if (sp.check.error != cad::io::StepBrepError::none)
      return CAD_EXPORT_ERROR;
    bytes = bytes_of(sp.text);
  } else {
    const cad::mesh::PartMesh pm = cad::mesh::part_mesh(part->state.body);
    if (!pm.ok)
      return CAD_MESH_ERROR;
    if (kind == CAD_FORMAT_STL) {
      bytes = cad::io::stl_binary(pm.mesh, "cad export");
    } else if (kind == CAD_FORMAT_3MF) {
      const std::optional<std::vector<std::uint8_t>> archive = cad::io::threemf(pm.mesh);
      if (!archive.has_value())
        return CAD_EXPORT_ERROR;
      bytes.assign(archive->begin(), archive->end());
    } else {
      bytes = bytes_of(cad::io::obj_text(pm.mesh, part->name));
    }
  }

  *size = bytes.size();
  if (buffer == nullptr)
    return CAD_OK;
  if (capacity < bytes.size())
    return CAD_BUFFER_TOO_SMALL;
  if (!bytes.empty())
    std::memcpy(buffer, bytes.data(), bytes.size());
  return CAD_OK;
}

}  // extern "C"
