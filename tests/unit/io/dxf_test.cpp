// dxf_test.cpp — acceptance tests for T-191: dxf_real and dxf_text in cad/io/dxf.hpp, the bytes of an
// ASCII DXF R12 file of 2D entities (docs/algorithms/dxf.md, "The file").
//
// - dxf_real: zero and -0.0 as "0"; whole numbers without a point; the fewest digits that read back;
//   fixed notation for tiny and huge values (no exponent); negative values; every result reads back;
// - push_group: the code right-aligned in 3 characters, then the value, each on its own line;
// - dxf_text: the exact file for no entities, for one entity of each kind, the entity order kept,
//   line breaks in the comment as spaces; the same input gives the same bytes.
#include "cad/io/dxf.hpp"
#include "cad_test.hpp"

#include <cstdlib>
#include <string>
#include <vector>

namespace io = cad::io;

namespace {

bool reads_back(double x) {
  const std::string s = io::dxf_real(x);
  const double back = std::strtod(s.c_str(), nullptr);
  return !(back < x) && !(back > x);
}

const std::string kHead =
    "999\nface f of p\n  0\nSECTION\n  2\nHEADER\n  9\n$ACADVER\n  1\nAC1009\n  9\n$INSUNITS\n 70\n4\n"
    "  0\nENDSEC\n  0\nSECTION\n  2\nENTITIES\n";
const std::string kTail = "  0\nENDSEC\n  0\nEOF\n";

io::DxfEntity line(double x0, double y0, double x1, double y1) {
  io::DxfEntity e;
  e.kind = io::DxfKind::line;
  e.x0 = x0;
  e.y0 = y0;
  e.x1 = x1;
  e.y1 = y1;
  return e;
}

}  // namespace

CAD_TEST(real_text) {
  CAD_CHECK(io::dxf_real(0.0) == "0");
  CAD_CHECK(io::dxf_real(-0.0) == "0");
  CAD_CHECK(io::dxf_real(100.0) == "100");
  CAD_CHECK(io::dxf_real(-3.0) == "-3");
  CAD_CHECK(io::dxf_real(0.1) == "0.1");
  CAD_CHECK(io::dxf_real(6.35) == "6.35");
  CAD_CHECK(io::dxf_real(-2.5) == "-2.5");
  CAD_CHECK(io::dxf_real(109668.881) == "109668.881");
  CAD_CHECK(io::dxf_real(1.0 / 3.0) == "0.3333333333333333");
  CAD_CHECK(io::dxf_real(0.1 + 0.2) == "0.30000000000000004");
  CAD_CHECK(io::dxf_real(1e-7) == "0.0000001");
  CAD_CHECK(io::dxf_real(-1.5e-5) == "-0.000015");
  CAD_CHECK(io::dxf_real(1e20) == "100000000000000000000");
  CAD_CHECK(io::dxf_real(213.84955592153875) == "213.84955592153875");
  const std::string big = io::dxf_real(1e300);
  CAD_CHECK(big.size() == 301 && big[0] == '1' && big.find('e') == std::string::npos);
  const double samples[] = {0.1, 6.35, 1.0 / 3.0, 1e-7, 123456.789, -98.76543210123, 5e-324, 1.7e308};
  for (const double x : samples) {
    CAD_CHECK(reads_back(x));
    CAD_CHECK(io::dxf_real(x).find('e') == std::string::npos);
  }
}

CAD_TEST(groups) {
  std::string out = "x";
  io::detail::push_group(out, 0, "SECTION");
  io::detail::push_group(out, 10, "1.5");
  io::detail::push_group(out, 999, "c");
  io::detail::push_group(out, 70, "");
  CAD_CHECK(out == "x  0\nSECTION\n 10\n1.5\n999\nc\n 70\n\n");
}

CAD_TEST(empty_file) {
  CAD_CHECK(io::dxf_text({}, "face f of p") == kHead + kTail);
  CAD_CHECK(io::dxf_text({}, "a\nb\rc") ==
            "999\na b c\n" + (kHead + kTail).substr(std::string("999\nface f of p\n").size()));
}

CAD_TEST(entities) {
  std::vector<io::DxfEntity> es;
  es.push_back(line(0.0, 10.0, 100.0, -0.0));
  io::DxfEntity c;
  c.kind = io::DxfKind::circle;
  c.x0 = 10.0;
  c.y0 = 50.0;
  c.radius = 2.5;
  c.x1 = 7.0;          // ignored
  c.start_deg = 90.0;  // ignored
  es.push_back(c);
  io::DxfEntity a;
  a.kind = io::DxfKind::arc;
  a.x0 = 67.0;
  a.y0 = 33.0;
  a.radius = 3.0;
  a.start_deg = 0.0;
  a.end_deg = 90.0;
  es.push_back(a);
  es.push_back(line(1.25, 2.0, 3.0, 4.75));
  const std::string want =
      kHead +
      "  0\nLINE\n  8\n0\n 10\n0\n 20\n10\n 30\n0\n 11\n100\n 21\n0\n 31\n0\n"
      "  0\nCIRCLE\n  8\n0\n 10\n10\n 20\n50\n 30\n0\n 40\n2.5\n"
      "  0\nARC\n  8\n0\n 10\n67\n 20\n33\n 30\n0\n 40\n3\n 50\n0\n 51\n90\n"
      "  0\nLINE\n  8\n0\n 10\n1.25\n 20\n2\n 30\n0\n 11\n3\n 21\n4.75\n 31\n0\n" +
      kTail;
  const std::string got = io::dxf_text(es, "face f of p");
  CAD_CHECK(got == want);
  CAD_CHECK(io::dxf_text(es, "face f of p") == got);

  std::vector<io::DxfEntity> arc_only{a};
  arc_only[0].start_deg = 270.0;
  arc_only[0].end_deg = 33.69006752597979;
  CAD_CHECK(io::dxf_text(arc_only, "face f of p") ==
            kHead + "  0\nARC\n  8\n0\n 10\n67\n 20\n33\n 30\n0\n 40\n3\n 50\n270\n 51\n33.69006752597979\n" +
                kTail);
}
