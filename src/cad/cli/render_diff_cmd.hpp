// render_diff_cmd.hpp — all of `cad render --diff OLD FILE` that does not touch the file system: the run
// from two part files' text to the bytes of one PNG that draws FILE (the new part) against OLD (the old
// one), so the program (a later task) only reads the two files, writes the bytes and prints.
//
// What the picture shows (D-064 points 2 and 3, SPEC §7.1.1): both parts are drawn from the same view
// with one fit, the two images are compared pixel by pixel, and the result is outlined and written as a
// PNG. The colours are diff_image's — unchanged keeps the new image's grey, added is green, removed is
// red (cad/mesh/render_diff.hpp).
//
// The steps, the first failure ending the run with status 1, its one line in err, and out and bytes
// empty:
//   1. the first four steps of run_render on FILE's text, naming opt.file in every line, then the same
//      on OLD's text naming opt.diff; each keeps its mesh and its part's name.
//   2. fit_view of the two meshes (OLD's first, then FILE's), opt.view and opt.size.
//   3. render_mesh_fit of each mesh with that fit.
//   4. diff_image of the two images.
//   5. draw_outlines of the diff.
//   6. png_rgb into bytes.
//   7. the out line naming FILE's part.
//
// Why one fit for both meshes (D-064 point 2): the two pictures are compared pixel by pixel, so a pixel
// has to mean the same place in both. fit_view takes the box of both meshes, and both draws use the fit
// it reports.
//
// Why the tolerance passed to diff_image is 1.0 / f.fit.scale (D-064 point 3): the depths are in the
// part's millimetres and f.fit.scale is the image's pixels per mm, so that tolerance is one pixel's
// width — a surface that moved less than a pixel is not a change in the picture. The outline step
// 4.0 / f.fit.scale is the same 4 pixels in millimetres `cad render` uses (D-059 point 2), and it comes
// from the same shared scale, so it follows the image's size.
//
// Why FILE is done before OLD: the new version is the subject of the picture, so its mistakes are
// reported first. Every error line names the file it is about (D-064 point 5) — the parse, build, mesh
// and empty-image lines name FILE or OLD, the render, diff and PNG lines name opt.file, the file the
// caller was asked to render.
//
// Why a part compared with itself gives exactly `cad render`'s image of it: two identical meshes have
// the box of one, so the fit and therefore the scale are render_mesh's, and diff_image keeps the new
// image's bytes where the two agree.
//
// Determinism (D-004): the bytes depend on the two sources and opt.view and opt.size only, never on the
// names — opt.file, opt.diff and opt.out appear only in the printed lines. render_mesh_fit and
// diff_image are fixed sequences, and the PNG writer is a fixed sequence of stored deflate blocks.
//
// Cost: two builds, two renders, the diff. The image is 3 * size * size bytes.
//
// Thread safety: run_render_diff is a pure function of its arguments and reads the two sources and opt
// only, so concurrent calls are safe.
//
// Only <array>, <cstddef>, <cstdint>, <optional>, <span>, <string>, <string_view>, <utility> and the
// cad headers below.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "cad/cli/render_cmd.hpp"
#include "cad/mesh/outline.hpp"
#include "cad/mesh/render.hpp"
#include "cad/mesh/render_diff.hpp"

namespace cad::cli::detail {

// What `cad render --diff` keeps from one part file once it is built and meshed: the triangles to draw
// and the part's name (the root statement's first argument) for the line it prints on success.
struct RenderDiffPart {
  cad::mesh::TriMesh mesh;
  std::string part;
};

// The first four steps of run_render — parse, the root must be `part`, build, mesh — done for one of the
// two files of `cad render --diff`.
// In: source, the part file's text, read only; name, the file name every error line names (opt.file for
// FILE, opt.diff for OLD); err, set to the failure's line and left unchanged on success.
// Returns the mesh and the part's name, or std::nullopt with err set to the same line run_render sets
// for that failure: the parse error line, "<file>:<line>:<col>: error: not a part: cad render renders
// `part` files\n", the build error line, or "<file>: error: <part_mesh error>\n".
// Cost: the build and the mesh dominate. Reads source only, so concurrent calls are safe.
inline std::optional<RenderDiffPart> render_diff_part(std::string_view source, std::string_view name,
                                                     std::string& err) {
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, err))
    return std::nullopt;
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    err = std::string(name) + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
          ": error: not a part: cad render renders `part` files\n";
    return std::nullopt;
  }
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    err = build_error_line(tree, b, name);
    return std::nullopt;
  }
  const PartMesh pm = part_mesh(b.state.body);
  if (!pm.ok) {
    err = std::string(name) + ": error: " + pm.error + "\n";
    return std::nullopt;
  }
  RenderDiffPart kept;
  kept.mesh = std::move(pm.mesh);
  kept.part = std::string{detail::stmt_arg_text(tree, tree.root, 0)};
  return kept;
}

// The line `cad render --diff` prints when a draw failed: the reason words render_png uses for what
// cad::mesh reported, naming the file the caller was asked to render.
inline std::string render_diff_render_line(const std::string& name, cad::mesh::RenderError error) {
  std::string reason;
  switch (error) {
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
  return name + ": error: cannot render: " + reason + "\n";
}

}  // namespace cad::cli::detail

namespace cad::cli {

// The whole of `cad render --diff OLD FILE` on the two part files' text, without the file system.
// In: old_source, OLD's text; new_source, FILE's text; opt, the options (opt.file names FILE in every
// line except the one about OLD, opt.diff names OLD in the lines its own steps report, opt.out is the
// path printed on success, opt.view and opt.size what to draw). The default opt.size is 800, inside
// fit_view's 16..4096, so a caller that sets nothing is never refused for its size.
// Returns status 0 with the bytes of the PNG and one line in out, or status 1 with one line in err, out
// empty and no bytes.
// Steps; the first failure ends the run:
//   1. detail::render_diff_part(new_source, opt.file), then detail::render_diff_part(old_source,
//      opt.diff); each failure sets err to the line that helper names. FILE first: the new version is
//      the subject, so its mistakes come first (D-064 point 5).
//   2. f = cad::mesh::fit_view({OLD's mesh, FILE's mesh}, opt.view, opt.size); f.error not none: err =
//      opt.file + ": error: cannot render: " + the reason + "\n", the reason "bad size", "the part has
//      no triangles", "the mesh has a bad point" or "the part has no extent in this view".
//   3. ro = cad::mesh::render_mesh_fit(OLD's mesh, opt.view, opt.size, f.fit) and rn = the same for
//      FILE's mesh; an error in either gives that same line with that error's reason.
//   4. d = cad::mesh::diff_image(ro.image, rn.image, 1.0 / f.fit.scale) — one pixel's width in the
//      part's mm (D-064 point 3); empty: err = opt.file + ": error: cannot render: the images differ in
//      size\n". After step 3 both images are opt.size by opt.size, so this line is not reachable.
//   5. cad::mesh::draw_outlines(*d, 4.0 / f.fit.scale, {40, 40, 40}) outlines the finished diff at a
//      step 4 pixels wide in the part's mm (D-059 point 2); its return value is not used.
//   6. bytes = cad::io::png_rgb(opt.size, opt.size, d->rgb); empty: err = opt.file +
//      ": error: cannot write PNG\n".
//   7. out = FILE's part name + ": wrote " + opt.out + "\n"; status 0.
// The bytes depend on the two sources and opt.view and opt.size only, never on the names.
// Cost: two builds, two renders, the diff. Reads the two sources and opt only, so concurrent calls are
// safe.
inline RenderRun run_render_diff(std::string_view old_source, std::string_view new_source,
                                 const RenderOptions& opt) {
  RenderRun run;
  std::optional<detail::RenderDiffPart> new_part =
      detail::render_diff_part(new_source, opt.file, run.err);
  if (!new_part) {
    run.status = 1;
    return run;
  }
  std::optional<detail::RenderDiffPart> old_part =
      detail::render_diff_part(old_source, opt.diff, run.err);
  if (!old_part) {
    run.status = 1;
    return run;
  }
  std::array<cad::mesh::TriMesh, 2> meshes{std::move(old_part->mesh), std::move(new_part->mesh)};
  const cad::mesh::FitResult f =
      cad::mesh::fit_view(std::span<const cad::mesh::TriMesh>{meshes.data(), meshes.size()}, opt.view,
                          opt.size);
  if (f.error != cad::mesh::RenderError::none) {
    run.status = 1;
    run.err = detail::render_diff_render_line(opt.file, f.error);
    return run;
  }
  const cad::mesh::RenderResult ro =
      cad::mesh::render_mesh_fit(meshes[0], opt.view, opt.size, f.fit);
  if (ro.error != cad::mesh::RenderError::none) {
    run.status = 1;
    run.err = detail::render_diff_render_line(opt.file, ro.error);
    return run;
  }
  const cad::mesh::RenderResult rn =
      cad::mesh::render_mesh_fit(meshes[1], opt.view, opt.size, f.fit);
  if (rn.error != cad::mesh::RenderError::none) {
    run.status = 1;
    run.err = detail::render_diff_render_line(opt.file, rn.error);
    return run;
  }
  std::optional<cad::mesh::Image> d =
      cad::mesh::diff_image(ro.image, rn.image, 1.0 / f.fit.scale);
  if (!d) {
    run.status = 1;
    run.err = opt.file + ": error: cannot render: the images differ in size\n";
    return run;
  }
  cad::mesh::draw_outlines(*d, 4.0 / f.fit.scale, std::array<std::uint8_t, 3>{40, 40, 40});
  run.bytes = cad::io::png_rgb(opt.size, opt.size, d->rgb);
  if (run.bytes.empty()) {
    run.status = 1;
    run.err = opt.file + ": error: cannot write PNG\n";
    run.bytes.clear();
    return run;
  }
  run.out = new_part->part + ": wrote " + opt.out + "\n";
  return run;
}

}  // namespace cad::cli
