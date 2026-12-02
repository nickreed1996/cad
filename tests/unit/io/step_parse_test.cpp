// step_parse_test.cpp — acceptance tests for T-441: parse_step and step_find in
// cad/io/step_parse.hpp (D-066 layer 2).
//
// - our own file (step_part_text of a stock block): the header records, one instance per line with
//   ids 1..N, the complex unit instances, the faces of the shell, a point's parameters;
// - a hand file with every parameter kind: typed values, nested and empty lists, $ and *, enumerations,
//   binaries, a user keyword, forward references, ids out of order and with gaps, comments, DATA with
//   parameters (Part 21 edition 3);
// - step_find by id, found and not found;
// - every error with its line and column: a lex error with its code, the file structure, an instance,
//   a parameter, a bad id, a duplicate id (the second definition), an undefined reference (the
//   reference), text after the end, a second DATA section; on an error everything is empty;
// - a file of 20000 instances with references in both directions.
#include "cad/io/step_parse.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_lex.hpp"
#include "cad/io/step_part.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
using PK = io::StepParamKind;
using E = io::StepParseError;

namespace {

constexpr std::uint32_t kNone = 0xFFFFFFFFu;

const io::StepRecord& rec(const io::StepData& d, std::uint64_t id, std::uint32_t k = 0) {
  const std::uint32_t i = io::step_find(d, id);
  return d.records[d.instances[i].first_record + k];
}

const io::StepParam& arg(const io::StepData& d, const io::StepRecord& r, std::uint32_t k) {
  return d.params[r.first + k];
}

const io::StepParam& child(const io::StepData& d, const io::StepParam& q, std::uint32_t k) {
  return d.params[q.first + k];
}

bool fails(std::string_view text, E e, std::uint32_t line, std::uint32_t column) {
  const io::StepData d = io::parse_step(text);
  return d.error == e && d.line == line && d.column == column && d.header.empty() &&
         d.instances.empty() && d.records.empty() && d.params.empty() && d.by_id.empty();
}

std::string wrap(std::string_view data) {
  return "ISO-10303-21;\nHEADER;\nFILE_NAME('x');\nENDSEC;\nDATA;\n" + std::string(data) +
         "ENDSEC;\nEND-ISO-10303-21;\n";
}

}  // namespace

CAD_TEST(our_own_file) {
  const cad::ops::StockBuild s = cad::ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_REQUIRE(s.error == cad::ops::StockError::none);
  std::vector<std::string> names;
  for (std::size_t f = 0; f < s.body.faces.size(); ++f) names.push_back("stock.f" + std::to_string(f));
  const io::StepPart p = io::step_part_text(s.body, names, "block", "0.1.0");
  CAD_REQUIRE(!p.text.empty());
  const io::StepData d = io::parse_step(p.text);
  CAD_REQUIRE(d.error == E::none);
  CAD_CHECK(d.line == 0u && d.column == 0u && d.lex_error == io::StepLexError::none);
  CAD_REQUIRE(d.header.size() == 3u);
  CAD_CHECK(d.header[0].name == "FILE_DESCRIPTION" && d.header[1].name == "FILE_NAME" &&
            d.header[2].name == "FILE_SCHEMA");
  CAD_CHECK(d.params[d.header[1].first].kind == PK::string &&
            d.params[d.header[1].first].text == "'block'");
  std::size_t lines = 0;
  for (std::size_t i = 0; i < p.text.size(); ++i)
    if (p.text[i] == '#' && (i == 0 || p.text[i - 1] == '\n')) ++lines;
  CAD_REQUIRE(d.instances.size() == lines);
  CAD_REQUIRE(d.by_id.size() == lines);
  for (std::size_t i = 0; i < lines; ++i) {
    CAD_CHECK(d.instances[i].id == i + 1);
    CAD_CHECK(d.by_id[i] == i);
    CAD_CHECK(io::step_find(d, i + 1) == i);
  }
  // Count the entity types; check the shell lists the six faces and the units are complex.
  std::size_t faces = 0, complex = 0;
  std::uint64_t shell = 0;
  for (const io::StepInstance& inst : d.instances) {
    if (inst.record_count > 1) {
      ++complex;
      continue;
    }
    CAD_CHECK(inst.record_count == 1u);
    const std::string_view n = d.records[inst.first_record].name;
    if (n == "ADVANCED_FACE") ++faces;
    if (n == "CLOSED_SHELL") shell = inst.id;
  }
  CAD_CHECK(faces == 6u);
  CAD_CHECK(complex == 4u);  // length, angle, solid angle units and the representation context
  CAD_REQUIRE(shell != 0);
  const io::StepParam& list = arg(d, rec(d, shell), 1);
  CAD_REQUIRE(list.kind == PK::list && list.count == 6u);
  for (std::uint32_t k = 0; k < 6; ++k) {
    const io::StepParam& f = child(d, list, k);
    CAD_REQUIRE(f.kind == PK::reference);
    CAD_CHECK(rec(d, f.ref).name == "ADVANCED_FACE");
    // The face's name is the first parameter, still encoded.
    CAD_CHECK(arg(d, rec(d, f.ref), 0).text.substr(0, 8) == "'stock.f");
  }
  // The length unit: (LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))
  bool found_mm = false;
  for (const io::StepInstance& inst : d.instances) {
    if (inst.record_count != 3) continue;
    const io::StepRecord* r = &d.records[inst.first_record];
    if (r[0].name != "LENGTH_UNIT") continue;
    found_mm = true;
    CAD_CHECK(r[0].count == 0u);
    CAD_CHECK(r[1].name == "NAMED_UNIT" && r[1].count == 1u && arg(d, r[1], 0).kind == PK::derived);
    CAD_CHECK(r[2].name == "SI_UNIT" && r[2].count == 2u);
    CAD_CHECK(arg(d, r[2], 0).kind == PK::enumeration && arg(d, r[2], 0).text == ".MILLI.");
    CAD_CHECK(arg(d, r[2], 1).text == ".METRE.");
  }
  CAD_CHECK(found_mm);
}

CAD_TEST(every_parameter_kind) {
  const std::string text =
      "ISO-10303-21;\n"
      "HEADER;\n"
      "/* a comment */ FILE_DESCRIPTION(('one','two'),'2;1');\n"
      "FILE_SCHEMA(());\n"
      "ENDSEC;\n"
      "DATA('d',('S1'));\n"
      "#30=CARTESIAN_POINT('p',(1.5,-2,3.E2));\n"
      "#7=EVERYTHING(#30,$,*,.T.,\"0F\",12,'s''t',(),((1,2),(#100)),LENGTH_MEASURE(0.01),\n"
      "  !EXT(POSITIVE_LENGTH_MEASURE(2.)));\n"
      "#100=(A()B(#7)C(1,(2)));\n"
      "#8=EMPTY();\n"
      "#9=!MY_ENTITY(1);\n"
      "ENDSEC;\n"
      "END-ISO-10303-21;\n";
  const io::StepData d = io::parse_step(text);
  CAD_REQUIRE(d.error == E::none);
  CAD_REQUIRE(d.header.size() == 2u);
  const io::StepParam& desc = d.params[d.header[0].first];
  CAD_CHECK(desc.kind == PK::list && desc.count == 2u && child(d, desc, 1).text == "'two'");
  CAD_CHECK(d.params[d.header[1].first].kind == PK::list && d.params[d.header[1].first].count == 0u);
  // Instances in file order, by_id in id order.
  // Every parameter value once, DATA's own parameters dropped: 5 in the header, 5 in #30, 19 in #7,
  // 4 in #100, none in #8, 1 in #9.
  CAD_CHECK(d.params.size() == 34u);
  CAD_REQUIRE(d.instances.size() == 5u);
  CAD_CHECK(rec(d, 9).name == "!MY_ENTITY" && rec(d, 9).count == 1u);
  CAD_CHECK(d.instances[0].id == 30u && d.instances[1].id == 7u && d.instances[2].id == 100u &&
            d.instances[3].id == 8u);
  CAD_CHECK(d.instances[1].line == 8u && d.instances[1].column == 1u);
  CAD_REQUIRE(d.by_id.size() == 5u);
  CAD_CHECK(d.by_id[0] == 1u && d.by_id[1] == 3u && d.by_id[2] == 4u && d.by_id[3] == 0u &&
            d.by_id[4] == 2u);
  CAD_CHECK(io::step_find(d, 7) == 1u && io::step_find(d, 100) == 2u && io::step_find(d, 8) == 3u &&
            io::step_find(d, 9) == 4u);
  CAD_CHECK(io::step_find(d, 1) == kNone && io::step_find(d, 31) == kNone &&
            io::step_find(d, 0xFFFFFFFFFFFFFFFFULL) == kNone);

  const io::StepRecord& pt = rec(d, 30);
  CAD_CHECK(pt.name == "CARTESIAN_POINT" && pt.count == 2u);
  const io::StepParam& xyz = arg(d, pt, 1);
  CAD_REQUIRE(xyz.kind == PK::list && xyz.count == 3u);
  CAD_CHECK(child(d, xyz, 0).kind == PK::real && child(d, xyz, 0).text == "1.5");
  CAD_CHECK(child(d, xyz, 1).kind == PK::integer && child(d, xyz, 1).text == "-2");
  CAD_CHECK(child(d, xyz, 2).kind == PK::real && child(d, xyz, 2).text == "3.E2");

  const io::StepRecord& ev = rec(d, 7);
  CAD_REQUIRE(ev.name == "EVERYTHING" && ev.count == 11u);
  const io::StepParam& r30 = arg(d, ev, 0);
  CAD_CHECK(r30.kind == PK::reference && r30.ref == 30u && r30.text == "#30" && r30.line == 8u &&
            r30.column == 15u);
  CAD_CHECK(arg(d, ev, 1).kind == PK::unset && arg(d, ev, 1).text == "$");
  CAD_CHECK(arg(d, ev, 2).kind == PK::derived && arg(d, ev, 2).text == "*");
  CAD_CHECK(arg(d, ev, 3).kind == PK::enumeration && arg(d, ev, 3).text == ".T.");
  CAD_CHECK(arg(d, ev, 4).kind == PK::binary && arg(d, ev, 4).text == "\"0F\"");
  CAD_CHECK(arg(d, ev, 5).kind == PK::integer && arg(d, ev, 5).text == "12");
  CAD_CHECK(arg(d, ev, 6).kind == PK::string && arg(d, ev, 6).text == "'s''t'");
  CAD_CHECK(arg(d, ev, 7).kind == PK::list && arg(d, ev, 7).count == 0u);
  const io::StepParam& nested = arg(d, ev, 8);
  CAD_REQUIRE(nested.kind == PK::list && nested.count == 2u);
  const io::StepParam& n0 = child(d, nested, 0);
  CAD_REQUIRE(n0.kind == PK::list && n0.count == 2u);
  CAD_CHECK(child(d, n0, 0).text == "1" && child(d, n0, 1).text == "2");
  const io::StepParam& n1 = child(d, nested, 1);
  CAD_REQUIRE(n1.kind == PK::list && n1.count == 1u);
  CAD_CHECK(child(d, n1, 0).kind == PK::reference && child(d, n1, 0).ref == 100u);  // forward
  const io::StepParam& typed = arg(d, ev, 9);
  CAD_REQUIRE(typed.kind == PK::typed && typed.text == "LENGTH_MEASURE" && typed.count == 1u);
  CAD_CHECK(child(d, typed, 0).kind == PK::real && child(d, typed, 0).text == "0.01");
  const io::StepParam& ext = arg(d, ev, 10);
  CAD_REQUIRE(ext.kind == PK::typed && ext.text == "!EXT" && ext.line == 9u && ext.column == 3u);
  const io::StepParam& inner = child(d, ext, 0);
  CAD_REQUIRE(inner.kind == PK::typed && inner.text == "POSITIVE_LENGTH_MEASURE");
  CAD_CHECK(child(d, inner, 0).text == "2.");

  const io::StepInstance& cx = d.instances[2];
  CAD_REQUIRE(cx.record_count == 3u);
  CAD_CHECK(d.records[cx.first_record].name == "A" && d.records[cx.first_record].count == 0u);
  CAD_CHECK(d.records[cx.first_record + 1].name == "B" &&
            arg(d, d.records[cx.first_record + 1], 0).ref == 7u);
  const io::StepRecord& c = d.records[cx.first_record + 2];
  CAD_CHECK(c.name == "C" && c.count == 2u && arg(d, c, 1).kind == PK::list && arg(d, c, 1).count == 1u);
  CAD_CHECK(rec(d, 8).name == "EMPTY" && rec(d, 8).count == 0u);
}

CAD_TEST(errors_with_positions) {
  // A lex error passes its code and position through.
  {
    const io::StepData d = io::parse_step(wrap("#1=A('x);\n"));
    CAD_CHECK(d.error == E::lex && d.lex_error == io::StepLexError::unterminated_string &&
              d.line == 6u && d.column == 6u && d.instances.empty() && d.params.empty());
  }
  CAD_CHECK(fails("", E::bad_structure, 1, 1));
  CAD_CHECK(fails("ISO-10303-21 HEADER;", E::bad_structure, 1, 14));
  CAD_CHECK(fails("ISO-10303-21;\nDATA;", E::bad_structure, 2, 1));
  CAD_CHECK(fails("ISO-10303-21;HEADER;#1=X();ENDSEC;", E::bad_structure, 1, 21));
  CAD_CHECK(fails("ISO-10303-21;HEADER;A()ENDSEC;", E::bad_instance, 1, 24));       // no ';'
  CAD_CHECK(fails("ISO-10303-21;HEADER;ENDSEC;DATA;ENDSEC;", E::bad_structure, 1, 40));
  CAD_CHECK(fails("ISO-10303-21;HEADER;ENDSEC;", E::bad_structure, 1, 28));
  CAD_CHECK(fails(wrap("#1 X();\n"), E::bad_instance, 6, 4));
  CAD_CHECK(fails(wrap("#1=X();\nY();\n"), E::bad_instance, 7, 1));
  CAD_CHECK(fails(wrap("#1=();\n"), E::bad_instance, 6, 5));
  CAD_CHECK(fails(wrap("#1=(A()3);\n"), E::bad_instance, 6, 8));
  CAD_CHECK(fails(wrap("#1=X;\n"), E::bad_instance, 6, 5));
  CAD_CHECK(fails(wrap("#1=X()\n#2=Y();\n"), E::bad_instance, 7, 1));
  CAD_CHECK(fails(wrap("#1=X(,);\n"), E::bad_param, 6, 6));
  CAD_CHECK(fails(wrap("#1=X(1,);\n"), E::bad_param, 6, 8));
  CAD_CHECK(fails(wrap("#1=X(1 2);\n"), E::bad_param, 6, 8));
  CAD_CHECK(fails(wrap("#1=X(=);\n"), E::bad_param, 6, 6));
  CAD_CHECK(fails(wrap("#1=X(M);\n"), E::bad_param, 6, 7));        // a typed value needs '('
  CAD_CHECK(fails(wrap("#1=X(M());\n"), E::bad_param, 6, 8));      // and exactly one value
  CAD_CHECK(fails(wrap("#1=X(M(1,2));\n"), E::bad_param, 6, 9));
  CAD_CHECK(fails(wrap("#1=X((1;\n"), E::bad_param, 6, 8));
  CAD_CHECK(fails(wrap("#1=X(((1 2),;\n"), E::bad_param, 6, 10));  // the first failing token
  CAD_CHECK(fails(wrap("#18446744073709551616=X();\n"), E::bad_id, 6, 1));
  CAD_CHECK(fails(wrap("#1=X(#18446744073709551616);\n"), E::bad_id, 6, 6));
  CAD_CHECK(fails(wrap("#1=X();\n#2=X();\n#1=Y();\n#2=Z();\n"), E::duplicate_id, 8, 1));
  CAD_CHECK(fails(wrap("#2=X();\n#1=X();\n#2=Y();\n#1=Z();\n"), E::duplicate_id, 8, 1));
  CAD_CHECK(fails(wrap("#1=X(#2);\n#2=X((#1,#3),#4);\n"), E::undefined_ref, 7, 10));
  CAD_CHECK(fails(wrap("#1=X(M(#9));\n"), E::undefined_ref, 6, 8));
  CAD_CHECK(fails(wrap("#5=(A(#6)B(#7));\n#6=X();\n"), E::undefined_ref, 6, 12));
  CAD_CHECK(fails(wrap("") + "X;", E::bad_structure, 8, 1));
  CAD_CHECK(fails(wrap("") + "DATA;ENDSEC;", E::bad_structure, 8, 1));
  CAD_CHECK(fails("ISO-10303-21;HEADER;ENDSEC;DATA;ENDSEC;DATA;ENDSEC;END-ISO-10303-21;",
                  E::bad_structure, 1, 40));
}

CAD_TEST(large_file) {
  // 20000 instances, each referring to the one before and the one after (forward), ids descending.
  const std::uint64_t n = 20000;
  std::string data;
  for (std::uint64_t k = n; k >= 1; --k) {
    data += "#" + std::to_string(k) + "=NODE(" + std::to_string(k) + ",(";
    data += k > 1 ? "#" + std::to_string(k - 1) : std::string("$");
    data += ",";
    data += k < n ? "#" + std::to_string(k + 1) : std::string("$");
    data += "));\n";
  }
  const std::string text = wrap(data);
  const io::StepData d = io::parse_step(text);
  CAD_REQUIRE(d.error == E::none);
  CAD_REQUIRE(d.instances.size() == n && d.by_id.size() == n);
  for (std::uint64_t k = 1; k <= n; k += 997) {
    const std::uint32_t i = io::step_find(d, k);
    CAD_REQUIRE(i == n - k);
    const io::StepRecord& r = d.records[d.instances[i].first_record];
    CAD_CHECK(d.params[r.first].text == std::to_string(k));
    const io::StepParam& l = d.params[r.first + 1];
    CAD_REQUIRE(l.kind == PK::list && l.count == 2u);
    if (k > 1) CAD_CHECK(d.params[l.first].ref == k - 1);
    if (k < n) CAD_CHECK(d.params[l.first + 1].ref == k + 1);
  }
  for (std::size_t i = 1; i < d.by_id.size(); ++i)
    CAD_CHECK(d.instances[d.by_id[i - 1]].id < d.instances[d.by_id[i]].id);
  // The same file with ids defined twice deep inside: the error is at the second definition of the
  // id whose second definition comes first, wherever a sort would put them.
  std::string dup;
  for (std::uint64_t k = 1; k <= 3000; ++k) {
    dup += "#" + std::to_string((k * 7919) % 3001) + "=N();\n";
    if (k == 2000) dup += "#" + std::to_string((1500 * 7919) % 3001) + "=SECOND();\n";
    if (k == 2500) dup += "#" + std::to_string((10 * 7919) % 3001) + "=THIRD();\n";
  }
  const io::StepData e = io::parse_step(wrap(dup));
  CAD_CHECK(e.error == E::duplicate_id && e.line == 6u + 2000u && e.column == 1u);
}
