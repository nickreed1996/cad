// build_cmd.hpp — the pure decisions of `cad build` (SPEC §10: read a part file, build it, report the
// result), the ones that are not the error line. The program (app/cad.cpp, a later task) only reads and
// writes files; every decision it makes is here or in build_errors.hpp (T-144), so each rule below is
// unit-testable without a file system.
//
// Usage: cad build [--names] [-o OUT.stl] [--] FILE
//
// The argument rules (parse_build_args), checked per argument in argument order: "--" switches to
// file-only mode and is not itself a file; "--names" sets names, and more than once is the same as once;
// "-o" takes the argument after it as the STL file name and skips it, so it is never read as an option;
// any other argument starting with '-' (including "-" alone) is an unknown option; anything else is the
// input file, and a second one is an error. After the loop, no file is an error. The first error in
// argument order wins, and error is left unchanged on success.
//
// Why -o takes the next argument verbatim. A file name may start with '-': the argument after -o names
// the file to write, it is not an option, so `cad build -o -out.stl bracket.part` writes "-out.stl"
// rather than refusing an unknown option.
//
// The names output (names_text): each face name on its own line, in face order — the same names
// `cad names` will show, since both are the body's face names in face order. Names are what a person
// reads and refers to (SPEC §3), so the lines carry no index, no column and nothing else to strip.
//
// The summary line (summary_line): `bracket: 23 faces, volume 110567.211 mm^3`. The volume is printed
// with "%.3f" — a fixed, locale-free C format, and the "C" locale is the default for a program that does
// not call setlocale, so the decimal separator is '.' in every build — and mm^3 because the millimetre
// is the kernel's length unit (D-002).
//
// Why the volume of the mesh (part_mesh) is not the exact volume: mesh_body replaces every arc with the
// chords of 64 segments per turn (kSegmentsPerTurn), so a recess wall becomes a 64-gon and the mesh's
// volume differs from the solid's. The mesh is what an STL file holds, so this is the number that
// matches the exported file; the exact volume needs the analytic one, later. part_mesh is the mesh the
// volume is measured on and the mesh written to the -o file.
//
// Cost: parse_build_args O(arguments); names_text O(sum of the name lengths); summary_line O(1);
// part_mesh is mesh_body's cost.
//
// Thread safety: every function is a pure function of its arguments and part_mesh reads the body only,
// so concurrent calls — on one const Body for part_mesh — are safe.
//
// Only <cstddef>, <cstdio>, <iterator>, <optional>, <span>, <string>, <string_view>, <utility>,
// <vector>, cad/mesh/body_mesh.hpp, cad/mesh/curved_mesh.hpp, cad/mesh/edge_samples.hpp and
// cad/topo/body.hpp.
#pragma once

#include <cstddef>
#include <cstdio>
#include <iterator>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/edge_samples.hpp"
#include "cad/topo/body.hpp"

namespace cad::cli {

// The options of `cad build`.
struct BuildOptions {
  std::string file;    // the part file
  std::string stl;     // -o: where to write the binary STL; empty: no file
  bool names = false;  // --names: print the face names
};

// Parses the arguments that follow `build` (args[0] is the first one after it), the rules the file
// header gives. For each argument a, in order, with files_only false at the start:
//   - when !files_only:
//       "--": files_only = true, next argument;
//       "--names": names = true, next argument (more than once is the same as once);
//       "-o": if a is the last argument: error "option '-o' needs a file name"; if -o was already
//             given: error "option '-o' given twice"; else stl = the next argument, whatever it is
//             (even "-x" or "--"), and that argument is skipped;
//       any other a starting with '-' (including "-" alone): error "unknown option '" + a + "'";
//   - otherwise (a file, or anything once files_only): if a file was already given: error "more than
//     one input file"; else file = a.
// After the loop, no file given: error "no input file".
// Returns the options, or std::nullopt on the first refusal with error set to its text (no newline);
// the first error in argument order wins and error is left unchanged on success. Reads args only.
inline std::optional<BuildOptions> parse_build_args(std::span<const std::string_view> args,
                                                    std::string& error) {
  BuildOptions opt;
  bool files_only = false;
  bool stl_given = false;
  bool file_given = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (!files_only) {
      if (a == "--") {
        files_only = true;
        continue;
      }
      if (a == "--names") {
        opt.names = true;
        continue;
      }
      if (a == "-o") {
        if (i + 1 >= args.size()) {
          error = "option '-o' needs a file name";
          return std::nullopt;
        }
        if (stl_given) {
          error = "option '-o' given twice";
          return std::nullopt;
        }
        stl_given = true;
        opt.stl = std::string(args[i + 1]);
        ++i;
        continue;
      }
      if (!a.empty() && a[0] == '-') {
        error = "unknown option '" + std::string(a) + "'";
        return std::nullopt;
      }
    }
    if (file_given) {
      error = "more than one input file";
      return std::nullopt;
    }
    file_given = true;
    opt.file = std::string(a);
  }
  if (!file_given) {
    error = "no input file";
    return std::nullopt;
  }
  return opt;
}

// The --names output: each name of names followed by "\n", in the order given (face order); the empty
// string for no names. names is read only.
inline std::string names_text(std::span<const std::string> names) {
  std::string out;
  for (const std::string& n : names) {
    out += n;
    out += '\n';
  }
  return out;
}

// The summary line: part + ": " + std::to_string(faces) + " faces, volume " + V + " mm^3\n", where V is
// volume printed with std::snprintf and "%.3f" into a char buffer of 64 — a volume needing more
// characters than the buffer holds is cut at its end. part is copied verbatim, whatever it contains;
// faces is the decimal face count. Reads no state, so concurrent calls are safe.
inline std::string summary_line(std::string_view part, std::size_t faces, double volume) {
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), "%.3f", volume);
  std::size_t len = static_cast<std::size_t>(n > 0 ? n : 0);
  if (len >= sizeof(buf)) {
    len = sizeof(buf) - 1;
  }
  std::string out(part);
  out += ": ";
  out += std::to_string(faces);
  out += " faces, volume ";
  out.append(buf, len);
  out += " mm^3\n";
  return out;
}

// The mesh of a built part: on success ok is true, mesh is the mesh and error is empty; on failure ok is
// false, mesh is empty (TriMesh{}) and error is the line naming the face that could not be meshed.
struct PartMesh {
  bool ok = false;
  cad::mesh::TriMesh mesh;
  std::string error;
};

namespace detail {

// The spelling of e's enumerator exactly as declared in cad/mesh/curved_mesh.hpp ("none" for none,
// "unsupported_face", "bridge_failed", "ear_clip_failed"); "unknown" for a value past the last. The
// array is correct only while the enumerators stay 0, 1, 2, 3 in that order, so a new enumerator goes
// into this array in the same place. O(1), reads constexpr data only.
inline std::string_view mesh_error_name(cad::mesh::CurvedMeshError e) noexcept {
  constexpr std::string_view k[] = {"none", "unsupported_face", "bridge_failed", "ear_clip_failed"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace detail

// The part's mesh: m = cad::mesh::mesh_body(body, cad::mesh::kSegmentsPerTurn), the mesh the volume is
// measured on and the mesh written to the -o file.
// In: body, built and valid for mesh_body's precondition (cad/mesh/curved_mesh.hpp). Reads it only.
// Out: on success ok and mesh = std::move(m.mesh), error empty. On failure ok false, an empty mesh and
// error = "cannot mesh face " + std::to_string(m.face.index) + ": " + detail::mesh_error_name(m.error)
// (no newline) — the failing face's index in the body's face array and the reason. Cost: mesh_body's.
inline PartMesh part_mesh(const cad::topo::Body& body) {
  cad::mesh::CurvedMesh m = cad::mesh::mesh_body(body, cad::mesh::kSegmentsPerTurn);
  if (m.error != cad::mesh::CurvedMeshError::none) {
    return PartMesh{false,
                    cad::mesh::TriMesh{},
                    "cannot mesh face " + std::to_string(m.face.index) + ": " +
                        std::string(detail::mesh_error_name(m.error))};
  }
  return PartMesh{true, std::move(m.mesh), std::string{}};
}

}  // namespace cad::cli
