// render_cmd.hpp — all of `cad render` that does not touch the file system: the argument rules and the
// run from a part file's text to the bytes of a PNG, so the program (a later task) only reads the part
// file, writes the bytes and prints.
//
// Usage: cad render [--diff OLD] [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE
//
// D-058 point 1: build the part and draw it. Where each decision lives: the arguments here, the drawing
// in cad/mesh/render.hpp (T-410), the outlines in cad/mesh/outline.hpp (T-413), the PNG file in
// cad/io/png.hpp (T-408). Parsing and building are `cad build`'s: detail::parse_text, build_part at
// kBuildTolerance, build_error_line, part_mesh. The split into this header and the program is the same
// as cad export's (cad/cli/export_run.hpp), for the same reason: everything here is testable without a
// disk.
//
// Why parse and build errors are the same lines cad build prints: one rule for the place and the
// message of an error in a part file, so one format is what a person always reads.
//
// Why OUT must end in ".png": PNG is all this command writes, so a file called x.stl or x.step holding a
// PNG would mislead whatever a person then opens it with. cad export reads the format from the extension
// because it writes several; here the extension has only one thing to confirm.
//
// The argument rules (parse_render_args), checked per argument in argument order, the first refusal
// wins: "--" switches to file-only mode and is not itself a file; "-o" takes the argument after it
// verbatim as the output file name and skips it, so a file name starting with '-' is never read as an
// option; "--diff" takes the argument after it verbatim as the old part file to compare FILE with and
// skips it, for the same reason; "--view" takes the argument after it as the view name, which must be
// exactly "iso", "top", "front" or "right"; "--size" takes the argument after it as the image side,
// which must be 1 to 4 ASCII digits whose value is 16 to 4096; any other argument starting with '-'
// ("-" alone included) is an unknown option; anything else is the input file, and a second one is an
// error. A missing or repeated option is an error, checked in that order (a missing argument first,
// then the repetition, then the value), so `--view x` before any file reports the view. After the loop,
// in this order: no file; only then the default OUT derived from FILE, so the extension error names the
// file that would be written; an OUT with no extension or an extension other than "png" (ASCII case
// folded); only then, when --diff was given, a FILE or OLD whose last four characters are ".asm".
//
// Why --diff OLD is an option and not a second file (D-064 point 1): `cad render FILE` keeps drawing one
// part exactly as before, and a CI job adds `--diff old.part` to get the change. OLD is taken verbatim
// like -o's file, so a name starting with '-' is never read as an option. Assemblies are refused for now
// (D-064 point 5), and the refusal comes after the checks every render has, in the order a reader meets
// them.
//
// Why --size takes digits only — no sign, no exponent, at most 4 of them: the rule is then exact and
// needs no number parsing, so "8e2", " 64", "0x40", "+64" and "64.0" are all refused rather than
// quietly read. 16 to 4096 is render_mesh's own range, so a size that reaches it is never refused twice.
//
// The run (run_render): parse; the root must be `part`; build; mesh the body; draw the image. Each
// step's failure is status 1 with one line in err and nothing else set. Drawing the image — render it,
// outline it, write the PNG — is render_png's, the same function an assembly will use (D-060 point 6),
// and the caller keeps its own out line.
//
// Why the outlines are a separate pass (D-059 point 1): render_mesh draws only the shaded triangles, so
// render_png puts the two together and outlines the finished image. The step passed to draw_outlines
// is 4.0 / r.scale — 4 pixels' width in the part's mm (D-059 point 2) — so a face at an angle is not
// striped while a pocket's or a hole's step is outlined, and because the scale is render_mesh's, the
// step follows the image's size. {40, 40, 40} is the grey the outlines are drawn in.
//
// Determinism (D-004): the bytes depend on source and opt alone, never on the file names — opt.file and
// opt.out appear only in the printed lines. The view's camera axes and light are fixed in
// cad/mesh/render.hpp, and the PNG writer is a fixed sequence of stored deflate blocks.
//
// Cost: the build and the render dominate the parse, the meshing and the PNG write; the image is
// 3 * size * size bytes.
//
// Thread safety: every function here is a pure function of its arguments and reads source and opt only,
// so concurrent calls are safe.
//
// Only <cstdint>, <optional>, <span>, <string>, <string_view>, <vector> and the cad headers below.
#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/export_cmd.hpp"
#include "cad/cli/export_run.hpp"
#include "cad/io/png.hpp"
#include "cad/mesh/outline.hpp"
#include "cad/mesh/render.hpp"

namespace cad::cli {

// The options of `cad render`: the part file to read, the PNG to write, the direction to draw from,
// the image's side in pixels and the older part file to compare with.
struct RenderOptions {
  std::string file;                                 // the part file
  std::string out;                                  // where to write: -o, or default_render_path(file)
  cad::mesh::View view = cad::mesh::View::iso;      // --view NAME
  std::uint32_t size = 800;                         // --size N, 16 to 4096, square
  std::string diff;  // --diff OLD: the old part file to compare FILE with; empty without --diff
};

// The file to write when -o was not given: file with its extension (and the '.' before it) removed and
// ".png" appended, so "examples/bracket.part" gives "examples/bracket.png". When file has no extension,
// ".png" is appended to all of it: "bracket" gives "bracket.png" and "dir/p" gives "dir/p.png"; a
// leading dot is kept, so the hidden file ".part" gives ".part.png". O(length of file); pure, so safe to
// call concurrently.
inline std::string default_render_path(std::string_view file) {
  const auto dot = detail::extension_dot(file);
  std::string result = (dot ? std::string(file.substr(0, *dot)) : std::string(file));
  result += ".png";
  return result;
}

// The decisions of `cad render [--diff OLD] [-o OUT.png] [--view iso|top|front|right] [--size N] [--]
// FILE`.
// Inputs: args, the arguments after `render`, read only; error, set to the refusal's text (no newline)
// on the first refusal and left unchanged on success. Returns the file, the output path (-o, or
// default_render_path(file) when -o was absent), the view, the size and the old part file (--diff, empty
// when absent), or std::nullopt when refused: a -o with nothing after it, -o twice, a --diff with nothing
// after it, --diff twice, a --view with nothing after it, --view twice, a --view name that is not exactly
// "iso", "top", "front" or "right", a --size with nothing after it, --size twice, a --size that is not 1
// to 4 ASCII digits from 16 to 4096, an argument starting with '-' that is none of the above ("-" alone
// included), a second input file, no input file, an output path that does not end in ".png" (ASCII case
// folded; a path with no extension is refused the same way), or --diff was given and the file or OLD ends
// in ".asm" (D-064 point 5). "--" switches to file-only mode, after which every argument is a file; -o,
// --diff, --view and --size take the next argument verbatim. The first refusal in argument order wins,
// then "no input file", then the extension, then the ".asm" check.
// O(arguments + their lengths); safe to call concurrently.
inline std::optional<RenderOptions> parse_render_args(std::span<const std::string_view> args,
                                                      std::string& error) {
  RenderOptions options;
  bool files_only = false;
  bool out_given = false;
  bool diff_given = false;
  bool view_given = false;
  bool size_given = false;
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
      if (a == "--diff") {
        if (i + 1 == args.size()) {
          error = "option '--diff' needs a file name";
          return std::nullopt;
        }
        if (diff_given) {
          error = "option '--diff' given twice";
          return std::nullopt;
        }
        options.diff = std::string(args[i + 1]);
        diff_given = true;
        ++i;
        continue;
      }
      if (a == "--view") {
        if (i + 1 == args.size()) {
          error = "option '--view' needs a view name";
          return std::nullopt;
        }
        if (view_given) {
          error = "option '--view' given twice";
          return std::nullopt;
        }
        const std::string_view name = args[i + 1];
        if (name == "iso")
          options.view = cad::mesh::View::iso;
        else if (name == "top")
          options.view = cad::mesh::View::top;
        else if (name == "front")
          options.view = cad::mesh::View::front;
        else if (name == "right")
          options.view = cad::mesh::View::right;
        else {
          error = "unknown view '" + std::string(name) + "': use iso, top, front or right";
          return std::nullopt;
        }
        view_given = true;
        ++i;
        continue;
      }
      if (a == "--size") {
        if (i + 1 == args.size()) {
          error = "option '--size' needs a number";
          return std::nullopt;
        }
        if (size_given) {
          error = "option '--size' given twice";
          return std::nullopt;
        }
        const std::string_view text = args[i + 1];
        bool ok = !text.empty() && text.size() <= 4u;
        std::uint32_t value = 0u;
        for (const char c : text) {
          if (c < '0' || c > '9') {
            ok = false;
            break;
          }
          value = value * 10u + static_cast<std::uint32_t>(c - '0');
        }
        if (!ok || value < 16u || value > 4096u) {
          error = "bad size '" + std::string(text) + "': use a whole number from 16 to 4096";
          return std::nullopt;
        }
        options.size = value;
        size_given = true;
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
    options.out = default_render_path(options.file);
  const auto dot = detail::extension_dot(options.out);
  if (!dot || !detail::equal_ignore_ascii_case(options.out.substr(*dot + 1), "png")) {
    error = "cad render writes PNG: '" + options.out + "' does not end in .png";
    return std::nullopt;
  }
  if (diff_given) {
    const auto ends_in_asm = [](const std::string& path) {
      return path.size() >= 4 && path.compare(path.size() - 4, 4, ".asm") == 0;
    };
    if (ends_in_asm(options.file) || ends_in_asm(options.diff)) {
      error = "cad render --diff compares two part files, not assemblies";
      return std::nullopt;
    }
  }
  return options;
}

// What `cad render` writes and prints: status 0 with the bytes of the PNG and one line in out, or status
// 1 with one line in err, out empty and no bytes.
struct RenderRun {
  int status = 0;
  std::string out;
  std::string err;
  std::vector<std::uint8_t> bytes;
};

// The image steps `cad render` does with a finished mesh: draw it, outline it, encode the PNG. A part
// and an assembly are drawn by the same function (D-060 point 6), so both are outlined and written the
// same way and report the same lines.
// In: mesh, the triangles to draw; opt, the options (opt.file names what is drawn in the message,
// opt.view and opt.size what to draw); run, whose status, err and bytes are written.
// Steps; each failure sets status 1, sets err to the one line below, clears bytes and returns false:
//   1. r = cad::mesh::render_mesh(mesh, opt.view, opt.size); r.error not none: err = opt.file +
//      ": error: cannot render: " + the reason + "\n", the reason naming what render_mesh reported:
//      "bad size", "the part has no triangles", "the mesh has a bad point" or "the part has no extent
//      in this view".
//   2. cad::mesh::draw_outlines(r.image, 4.0 / r.scale, {40, 40, 40}) outlines the finished image: its
//      silhouettes and depth steps, at a step 4 pixels wide in the part's mm (D-059 points 1 and 2).
//      Its return value is not used.
//   3. bytes = cad::io::png_rgb(opt.size, opt.size, r.image.rgb); empty: err = opt.file +
//      ": error: cannot write PNG\n".
// On success bytes holds the PNG and the function returns true, leaving status and err as the caller
// set them. run.out is never touched: the caller prints its own line, naming the part or the assembly.
// A refusal clears bytes, so a run never holds both an error and an image.
// The bytes depend on mesh and opt alone, never on opt.file, which appears only in the message.
// Cost: the render dominates; the image is 3 * size * size bytes. Reads mesh and opt and writes run
// only, so concurrent calls on separate runs are safe.
inline bool render_png(const cad::mesh::TriMesh& mesh, const RenderOptions& opt, RenderRun& run) {
  cad::mesh::RenderResult r = cad::mesh::render_mesh(mesh, opt.view, opt.size);
  if (r.error != cad::mesh::RenderError::none) {
    std::string reason;
    switch (r.error) {
    case cad::mesh::RenderError::none:
      break;
    case cad::mesh::RenderError::bad_size:
      reason = "bad size";
      break;
    case cad::mesh::RenderError::empty:
      reason = "the part has no triangles";
      break;
    case cad::mesh::RenderError::bad_point:
      reason = "the mesh has a bad point";
      break;
    case cad::mesh::RenderError::flat:
      reason = "the part has no extent in this view";
      break;
    }
    run.status = 1;
    run.err = opt.file + ": error: cannot render: " + reason + "\n";
    run.bytes.clear();
    return false;
  }
  cad::mesh::draw_outlines(r.image, 4.0 / r.scale, {40, 40, 40});
  run.bytes = cad::io::png_rgb(opt.size, opt.size, r.image.rgb);
  if (run.bytes.empty()) {
    run.status = 1;
    run.err = opt.file + ": error: cannot write PNG\n";
    run.bytes.clear();
    return false;
  }
  return true;
}

// The whole of `cad render` on one part file's text, without the file system.
// In: source, the part file's text; opt, the options (opt.file names the part file in messages, opt.out
// is the path printed on success, opt.view and opt.size what to draw). The default opt.size is 800,
// inside render_mesh's 16..4096, so a caller that sets nothing is never refused for its size.
// Steps; each failure sets status 1 and err, and leaves out and bytes empty:
//   1. detail::parse_text(source, opt.file, tree, err) fails → status 1 (err is already set).
//   2. The root statement's keyword is not "part": err = opt.file + ":" + line + ":" + column +
//      ": error: not a part: cad render renders `part` files\n" (the root's line and column).
//   3. b = build_part(tree, tree.root, kBuildTolerance); failure: err = build_error_line(tree, b,
//      opt.file).
//   4. pm = part_mesh(b.state.body); !pm.ok: err = opt.file + ": error: " + pm.error + "\n".
//   5. render_png(pm.mesh, opt, run) → false: status 1 with the line render_png set in err (the render
//      and the PNG write are that function's, so a part and an assembly share them, D-060 point 6).
//   6. out = the part's name + ": wrote " + opt.out + "\n"; status 0.
// Cost: the build and the render dominate. Reads source and opt only, so concurrent calls are safe.
inline RenderRun run_render(std::string_view source, const RenderOptions& opt) {
  RenderRun run;
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, opt.file, tree, run.err)) {
    run.status = 1;
    return run;
  }
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = opt.file + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
              ": error: not a part: cad render renders `part` files\n";
    return run;
  }
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    run.status = 1;
    run.err = build_error_line(tree, b, opt.file);
    return run;
  }
  const PartMesh pm = part_mesh(b.state.body);
  if (!pm.ok) {
    run.status = 1;
    run.err = opt.file + ": error: " + pm.error + "\n";
    return run;
  }
  if (!render_png(pm.mesh, opt, run))
    return run;
  const std::string part{detail::stmt_arg_text(tree, tree.root, 0)};
  run.out = part + ": wrote " + opt.out + "\n";
  return run;
}

}  // namespace cad::cli
