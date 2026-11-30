// asm_render_test.cpp — acceptance tests for T-416: run_asm_render, `cad render` of an assembly without the
// file system (cad/cli/asm_render.hpp; D-060).
//
// - the image: every instance's part moved where the assembly puts it, meshed, the meshes appended in
//   instance order (indices shifted), then render_png; status 0 and "<assembly>: wrote <OUT>";
//   one instance at the origin gives exactly run_render's image of that part;
// - the parts are read through the reader, once per use, from the assembly's folder;
// - what stops it, status 1 and one error line, in asm_step_text's order: parse, not an assembly, use,
//   instance, no instance ("nothing to render"), placement, loading the parts; then render_png's lines.
#include "cad/cli/asm_render.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/asm_parts.hpp"
#include "cad/cli/render_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/place_body.hpp"
#include "cad/topo/body.hpp"

namespace c = cad::cli;
namespace l = cad::lang;
namespace m = cad::math;
namespace mm = cad::mesh;

namespace {

const char* kBox =
    "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
    "    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
const char* kPlate = "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n";

struct Disk {
  std::vector<std::string> asked;
  c::ReadFile reader() {
    return [this](const std::string& path, std::string& text) {
      asked.push_back(path);
      if (path == "w/box.part") {
        text = kBox;
        return true;
      }
      if (path == "w/sub/plate.part") {
        text = kPlate;
        return true;
      }
      if (path == "w/broken.part") {
        text = "part \"b\" {\n";
        return true;
      }
      return false;
    };
  }
};

c::RenderOptions opts(std::string file, std::uint32_t size = 96, mm::View v = mm::View::iso) {
  c::RenderOptions o;
  o.file = std::move(file);
  o.out = "o.png";
  o.view = v;
  o.size = size;
  return o;
}

cad::topo::Body built(const char* src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  cad::model::BuildResult r = cad::model::build_part(tree, tree.root, c::kBuildTolerance);
  return r.state.body;
}

// Appends b to a: b's points after a's, b's triangle indices shifted by a's point count.
void append(mm::TriMesh& a, const mm::TriMesh& b) {
  const auto base = static_cast<std::uint32_t>(a.points.size());
  a.points.insert(a.points.end(), b.points.begin(), b.points.end());
  for (const auto& t : b.tris) a.tris.push_back({t[0] + base, t[1] + base, t[2] + base});
}

const char* kUses =
    "assembly \"enclosure\" {\n"                               // 1
    "  use part box from \"box.part\"\n"                       // 2
    "  use part plate from \"sub/plate.part\"\n";              // 3

c::RenderRun run(const std::string& rest, const c::RenderOptions& o, std::vector<std::string>* asked = nullptr) {
  Disk disk;
  const c::RenderRun r = c::run_asm_render(std::string(kUses) + rest + "}\n", o, disk.reader());
  if (asked != nullptr) *asked = disk.asked;
  return r;
}

bool stops(const std::string& rest, const std::string& line) {
  const c::RenderRun r = run(rest, opts("w/e.asm"));
  return r.status == 1 && r.out.empty() && r.bytes.empty() && r.err == line;
}

}  // namespace

CAD_TEST(the_image) {
  std::vector<std::string> asked;
  const std::string three = "  instance plate \"lid\" at(10, 10, 20)\n"     // 4
                            "  instance box \"base\" at(0, 0, 0)\n"         // 5
                            "  instance box \"second\" at(150, 0, 0)\n";    // 6
  const c::RenderRun r = run(three, opts("w/e.asm"), &asked);
  CAD_REQUIRE(r.status == 0 && r.err.empty() && !r.bytes.empty());
  CAD_CHECK(r.out == "enclosure: wrote o.png\n");
  CAD_CHECK(asked == std::vector<std::string>({"w/box.part", "w/sub/plate.part"}));
  // Exactly render_png of the three meshes appended in instance order.
  const cad::topo::Body box = built(kBox);
  const cad::topo::Body plate = built(kPlate);
  mm::TriMesh all;
  const mm::PartMesh lid = mm::part_mesh(cad::ops::placed_body(plate, m::translation(m::Vec3{10.0, 10.0, 20.0})));
  const mm::PartMesh base = mm::part_mesh(cad::ops::placed_body(box, m::Transform{}));
  const mm::PartMesh second = mm::part_mesh(cad::ops::placed_body(box, m::translation(m::Vec3{150.0, 0.0, 0.0})));
  CAD_REQUIRE(lid.ok && base.ok && second.ok);
  append(all, lid.mesh);
  append(all, base.mesh);
  append(all, second.mesh);
  c::RenderRun want;
  CAD_REQUIRE(c::render_png(all, opts("w/e.asm"), want));
  CAD_CHECK(r.bytes == want.bytes);
  // The file names do not reach the bytes (the parts are found from the folder, so it stays w/); the
  // view does.
  const c::RenderOptions other = [] {
    c::RenderOptions o = opts("w/other.asm");
    o.out = "z.png";
    return o;
  }();
  const c::RenderRun again = run(three, other);
  CAD_CHECK(again.status == 0 && again.bytes == r.bytes && again.out == "enclosure: wrote z.png\n");
  CAD_CHECK(run(three, opts("w/e.asm", 96, mm::View::top)).bytes != r.bytes);
}

CAD_TEST(one_instance_is_the_part) {
  const c::RenderRun a = run("  instance box \"base\" at(0, 0, 0)\n", opts("w/e.asm", 120, mm::View::top));
  const c::RenderRun p = c::run_render(kBox, opts("w/box.part", 120, mm::View::top));
  CAD_REQUIRE(a.status == 0 && p.status == 0);
  CAD_CHECK(a.bytes == p.bytes);
}

CAD_TEST(what_stops_it) {
  {
    Disk disk;
    const c::RenderRun r = c::run_asm_render("assembly \"e\" {\n", opts("w/e.asm"), disk.reader());
    CAD_CHECK(r.status == 1 && r.bytes.empty() && r.out.empty() && r.err == "w/e.asm:2:1: error: expected '}'\n");
    const c::RenderRun p = c::run_asm_render(kPlate, opts("w/p.part"), disk.reader());
    CAD_CHECK(p.status == 1 && p.bytes.empty() && p.err == "w/p.part:1:1: error: not an assembly\n");
    CAD_CHECK(disk.asked.empty());
  }
  CAD_CHECK(stops("  use part x from \"x.step\"\n  instance nobody \"a\" at(0, 0, 0)\n",
                  "w/e.asm:4:3: error: use: bad_path\n"));
  CAD_CHECK(stops("  instance nobody \"a\" at(0, 0, 0)\n", "w/e.asm:4:3: error: instance: unknown_part\n"));
  std::vector<std::string> asked;
  const c::RenderRun none = run("  use part gone from \"gone.part\"\n", opts("w/e.asm"), &asked);
  CAD_CHECK(none.status == 1 && none.bytes.empty() &&
            none.err == "w/e.asm:1:1: error: nothing to render: the assembly has no instance\n");
  CAD_CHECK(asked.empty());
  const c::RenderRun place = run("  instance box \"base\" at(0, 0, nothing)\n", opts("w/e.asm"), &asked);
  CAD_CHECK(place.status == 1 && place.bytes.empty() && place.err.starts_with("w/e.asm:4:") &&
            place.err.find(": error: instance: ") != std::string::npos && asked.empty());
  CAD_CHECK(stops("  use part gone from \"gone.part\"\n  instance box \"base\" at(0, 0, 0)\n",
                  "w/e.asm:4:3: error: use: cannot read 'w/gone.part'\n"));
  CAD_CHECK(stops("  use part b from \"broken.part\"\n  instance box \"base\" at(0, 0, 0)\n",
                  "w/broken.part:2:1: error: expected '}'\n"));
  // render_png's own refusal, with the assembly's file name.
  const c::RenderRun small = run("  instance box \"base\" at(0, 0, 0)\n", opts("w/e.asm", 8));
  CAD_CHECK(small.status == 1 && small.out.empty() && small.bytes.empty() &&
            small.err == "w/e.asm: error: cannot render: bad size\n");
}
