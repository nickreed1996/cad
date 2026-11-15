// export_cmd.hpp — the argument decisions of `cad export` (SPEC §10): read a part file and write it as
// a mesh or exchange file in another CAD program's format. The command itself (a later task) only builds
// the part, writes the file and prints; every decision it makes about the arguments is here, so each rule
// below is unit-testable without a file system.
//
// Usage: cad export [-o OUT] [--] FILE
//
// FILE is a part file. The extension of OUT picks the format: ".step" or ".stp" is STEP AP242, ".stl" is
// binary STL, ".3mf" is 3MF and ".obj" is Wavefront OBJ. Any other extension is refused.
//
// Why the format comes from OUT's extension. One rule, the obvious one, is all that is needed to say
// which format to write, and it is the rule the other tools use when they write by file name. A
// --format flag would add a second way to say the same thing, which can disagree with the name of the
// file a person then opens.
//
// Why the default OUT is FILE with ".step". Without -o there is no name to read a format from, and STEP
// is the format the other CAD tools open as a solid (M6 exit), so the default writes the file a person
// is most likely to want. Replacing the extension keeps the output next to the part it came from.
//
// The argument rules (parse_export_args), checked per argument in argument order: "--" switches to
// file-only mode and is not itself a file; "-o" takes the argument after it as the output file name and
// skips it, so it is never read as an option, and a second -o or a -o with nothing after it is an error;
// any other argument starting with '-' (including "-" alone) is an unknown option; anything else is the
// input file, and a second one is an error. After the loop, no file is an error, and only then is the
// default OUT derived from FILE, so the format error names the file that would be written. The first
// error in argument order wins, and error is left unchanged on success.
//
// Why -o takes the next argument verbatim. A file name may start with '-': the argument after -o names
// the file to write, it is not an option, so `cad export -o -out.step bracket.part` writes "-out.step"
// rather than refusing an unknown option. This is the same rule as in cad build.
//
// What counts as the extension of a path: the text after the last '.' of the path, only when that '.' is
// inside the base name (the part after the last '/') and is not the base name's first character. A
// leading dot is therefore never an extension: ".part" is a hidden file named ".part", not an empty name
// with the extension "part", and "dir/.stl" is a hidden file inside "dir". "a." has the empty extension,
// which matches no format.
//
// Why the extension is compared with ASCII case folding only: only 'A'..'Z' fold to 'a'..'z', so the
// result does not depend on the locale (D-004). Whole text is compared against whole text, so "steps" is
// not the "step" format.
//
// Cost: export_format and default_export_path are O(length of the path), parse_export_args
// O(arguments + their lengths), all with one allocation per returned string.
//
// Thread safety: every function here is a pure function of its arguments and reads args only, so
// concurrent calls are safe.
//
// Only <cstddef>, <cstdint>, <optional>, <span>, <string> and <string_view>.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace cad::cli {

// The file formats cad export writes.
enum class ExportFormat : std::uint8_t { step, stl, threemf, obj };

// The options of `cad export`: the part file to read, the file to write, and the format read back from
// out's extension.
struct ExportOptions {
  std::string file;                          // the part file
  std::string out;                           // where to write: -o, or default_export_path(file)
  ExportFormat format = ExportFormat::step;  // from out's extension
};

namespace detail {

// Index of the '.' that starts path's extension, or nullopt when path has none. The '.' counts only when
// it is inside the base name (after the last '/') and is not that name's first character. O(length of
// path); pure, so safe to call concurrently.
inline std::optional<std::size_t> extension_dot(std::string_view path) {
  const std::size_t slash = path.find_last_of('/');
  const std::size_t base = (slash == std::string_view::npos) ? 0 : slash + 1;
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string_view::npos || dot < base || dot == base)
    return std::nullopt;
  return dot;
}

// True when a and b are the same text with ASCII 'A'..'Z' folded to 'a'..'z' and everything else taken
// as it is; no locale is consulted. Sizes are compared first, so "steps" never equals "step". O(length
// of a); pure, so safe to call concurrently.
inline bool equal_ignore_ascii_case(std::string_view a, std::string_view b) {
  if (a.size() != b.size())
    return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const char c = a[i];
    const char f = (c >= 'A' && c <= 'Z') ? static_cast<char>(static_cast<int>(c) + ('a' - 'A')) : c;
    if (f != b[i])
      return false;
  }
  return true;
}

}  // namespace detail

// The format to write path as, read from its extension. Inputs: path, a file name, with no requirement
// on case ("BRACKET.STP" and "Bracket.Stp" are the step format). Returns step for "step" or "stp", stl
// for "stl", threemf for "3mf" and obj for "obj"; std::nullopt when path has no extension and for any
// other extension, including the empty one of "a." and an unknown one such as "steps". O(length of
// path); pure, so safe to call concurrently.
inline std::optional<ExportFormat> export_format(std::string_view path) {
  const auto dot = detail::extension_dot(path);
  if (!dot)
    return std::nullopt;
  const std::string_view ext = path.substr(*dot + 1);
  if (detail::equal_ignore_ascii_case(ext, "step") || detail::equal_ignore_ascii_case(ext, "stp"))
    return ExportFormat::step;
  if (detail::equal_ignore_ascii_case(ext, "stl"))
    return ExportFormat::stl;
  if (detail::equal_ignore_ascii_case(ext, "3mf"))
    return ExportFormat::threemf;
  if (detail::equal_ignore_ascii_case(ext, "obj"))
    return ExportFormat::obj;
  return std::nullopt;
}

// The file to write when -o was not given: file with its extension (and the '.' before it) removed and
// ".step" appended, so "examples/bracket.part" gives "examples/bracket.step". When file has no
// extension, ".step" is appended to all of it: "bracket" gives "bracket.step", "dir.v2/bracket" gives
// "dir.v2/bracket.step", and a leading dot is kept, so "dir/.part" gives "dir/.part.step" and the
// extension-less "a." gives "a.step". O(length of file); pure, so safe to call concurrently.
inline std::string default_export_path(std::string_view file) {
  const auto dot = detail::extension_dot(file);
  std::string result = (dot ? std::string(file.substr(0, *dot)) : std::string(file));
  result += ".step";
  return result;
}

// The decisions of `cad export [-o OUT] [--] FILE`. Inputs: args, the arguments after `export`, read
// only; error, set to the refusal's text (no newline) on the first refusal and left unchanged on
// success. Returns the file, the output path (-o, or default_export_path(file) when -o was absent) and
// the format read from the output path's extension, or std::nullopt when refused: a -o with nothing
// after it, -o twice, an argument starting with '-' that is not one of the above ("-" alone included), a
// second input file, no input file, or an output path whose extension names no format. "--" switches to
// file-only mode, after which every argument is a file; -o takes the next argument verbatim. The first
// refusal in argument order wins. O(arguments + their lengths); safe to call concurrently.
inline std::optional<ExportOptions> parse_export_args(std::span<const std::string_view> args,
                                                      std::string& error) {
  ExportOptions options;
  bool files_only = false;
  bool out_given = false;
  bool file_given = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (!files_only) {
      if (a == "--") {
        files_only = true;
        continue;
      }
      if (a == "-o") {
        if (i + 1 == args.size()) {
          error = "option '-o' needs a file name";
          return std::nullopt;
        }
        if (out_given) {
          error = "option '-o' given twice";
          return std::nullopt;
        }
        options.out = std::string(args[i + 1]);
        out_given = true;
        ++i;
        continue;
      }
      if (!a.empty() && a.front() == '-') {
        error = "unknown option '" + std::string(a) + "'";
        return std::nullopt;
      }
    }
    if (file_given) {
      error = "more than one input file";
      return std::nullopt;
    }
    options.file = std::string(a);
    file_given = true;
  }
  if (!file_given) {
    error = "no input file";
    return std::nullopt;
  }
  if (!out_given)
    options.out = default_export_path(options.file);
  const auto format = export_format(options.out);
  if (!format) {
    error = "cannot tell the format of '" + options.out + "': use .step, .stp, .stl, .3mf or .obj";
    return std::nullopt;
  }
  options.format = *format;
  return options;
}

}  // namespace cad::cli
