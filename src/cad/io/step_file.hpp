// step_file.hpp — the numbered instance list of a STEP file and the whole file text around it.
//
// What a STEP file is made of (docs/algorithms/step.md). A clear-text ISO 10303-21 file has three
// parts: a header section between HEADER; and ENDSEC; that describes the file, a data section between
// DATA; and ENDSEC; that holds the entities, and a trailer END-ISO-10303-21; at the end. Every entity
// in the data section is an instance with a number, written "#n=<entity>;", and other instances refer
// to it by that number. StepFile holds the data section — the instance texts without their "#n=" and
// their ";" — and step_file_text writes the file around it.
//
// Numbering. instances[k] is instance #(k + 1): the number is a plain counter, the position in the
// vector, and nothing else. The writers add instances bottom-up — the leaves of the model first, the
// entities that point at them after — so every reference points back to an instance already written
// and the file reads top to bottom.
//
// The time stamp. FILE_NAME carries '1970-01-01T00:00:00', the epoch, always. The same part then
// gives the same bytes on every day and in every build (D-004); a tool that needs a date reads the
// file's modification time.
//
// The text. Every line ends in "\n" only, and each instance is one line of the data section. The
// instance text is written as it stands; the name and the version go through step_string, which
// escapes anything that is not printable ASCII, so a newline in a part name cannot become a line break.
//
// The version. The library version in the FILE_NAME line is a parameter rather than a constant from
// cad::core, so this header needs no library source file and the tests can fix it.
//
// Cost: step_add, step_ref, step_list and step_entity are linear in their text; step_file_text is
// linear in the whole file, the instances plus the fixed header.
//
// Thread safety: step_ref, step_list, step_entity and step_file_text read only their arguments, so
// calls from several threads are safe. step_add appends to the file it is given; one StepFile must be
// written by one thread at a time.
//
// Only <cstddef>, <span>, <string>, <string_view>, <utility>, <vector> and "cad/io/step_text.hpp".
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/io/step_text.hpp"

namespace cad::io {

// The data section of a STEP file: instances[k] is the text of instance #(k + 1), without the "#n="
// in front and the ";" after, e.g. "VERTEX_POINT('',#1)". The instances are in the order they were
// added; step_file_text puts the rest of the file around them.
struct StepFile {
  std::vector<std::string> instances;
};

// Appends text as the next instance of file and returns its number: file.instances.size() after the
// append, as int (1 for the first). In: text, the entity text exactly as it is written between "#n="
// and ";", e.g. the result of step_entity — copied as it stands. Always succeeds.
inline int step_add(StepFile& file, std::string text) {
  file.instances.push_back(std::move(text));
  return static_cast<int>(file.instances.size());
}

// The text that refers to instance number n: "#" + std::to_string(n), e.g. 1 → "#1". The callers pass
// a number returned by step_add.
inline std::string step_ref(int n) {
  return "#" + std::to_string(n);
}

// A STEP parameter list: "(" + the items joined by "," (no spaces) + ")", e.g. {"#1", "#2"} →
// "(#1,#2)". In: items, already-converted parameter texts (step_ref, step_string, step_list, .T.).
// Empty gives "()" ; the items are written as they stand, so a list nests.
inline std::string step_list(std::span<const std::string> items) {
  std::string out;
  out.push_back('(');
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (i != 0)
      out.push_back(',');
    out += items[i];
  }
  out.push_back(')');
  return out;
}

// One instance's text: std::string(type) + step_list(attributes), e.g. step_entity("EDGE_CURVE",
// {"''", "#1", "#2", "#3", ".T."}) → "EDGE_CURVE('',#1,#2,#3,.T.)". In: type, the entity name with no
// space before the parenthesis; attributes, the parameters in order — empty gives "TYPE()".
inline std::string step_entity(std::string_view type, std::span<const std::string> attributes) {
  return std::string(type) + step_list(attributes);
}

// The whole file text: the header section, the data section with one line per instance numbered from
// 1 in vector order, the trailer, every line ending in "\n" only. In: file, the instances;
// name, the part name, quoted with step_string; version, the library version (the caller passes
// cad::core::version()), written on the FILE_NAME line as "cad " + version. An empty file gives the
// header, an empty data section ("DATA;" directly above "ENDSEC;") and the trailer. The time stamp is
// the epoch, so the same inputs always give the same bytes. Cost: linear in the result.
inline std::string step_file_text(const StepFile& file, std::string_view name,
                                  std::string_view version) {
  std::string out = "ISO-10303-21;\n"
                    "HEADER;\n"
                    "FILE_DESCRIPTION(('cad part'),'2;1');\n";
  out += "FILE_NAME(" + step_string(name) + ",'1970-01-01T00:00:00',(''),('')," +
         step_string(std::string("cad ") + std::string(version)) + ",'cad','');\n";
  out += "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'))"
         ";\n"
         "ENDSEC;\n"
         "DATA;\n";
  for (std::size_t i = 0; i < file.instances.size(); ++i) {
    out += step_ref(static_cast<int>(i + 1));
    out.push_back('=');
    out += file.instances[i];
    out.push_back(';');
    out.push_back('\n');
  }
  out += "ENDSEC;\nEND-ISO-10303-21;\n";
  return out;
}

} // namespace cad::io
