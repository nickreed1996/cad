// fastener_designation_test.cpp — acceptance tests for T-354: reading a fastener's standard
// designation (cad/model/fastener_designation.hpp: Designation, parse_designation; SPEC §6.5,
// D-044).
//
// - `ISO 4762 M5x12`: the organisation, the standard's number, a thread of 5 mm, 12 mm long;
// - a size without a length (`M6`), a plain nominal size (`ISO 7089 5`), decimals (`M2.5x6`);
// - the three words may have any number of spaces around them;
// - each error, in the fixed order: form, organisation, number, size; a failed parse leaves the
//   value at its defaults.
#include "cad/model/fastener_designation.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>

namespace m = cad::model;
using E = m::DesignationError;

namespace {

bool is(std::string_view text, const char* org, std::uint32_t number, bool thread, double diameter,
        bool has_length, double length) {
  const m::DesignationResult r = m::parse_designation(text);
  return r.error == E::none && r.value.org == org && r.value.number == number &&
         r.value.thread == thread && r.value.diameter == diameter &&
         r.value.has_length == has_length && r.value.length == length;
}

bool fails(std::string_view text, E e) {
  const m::DesignationResult r = m::parse_designation(text);
  return r.error == e && r.value.org.empty() && r.value.number == 0 && !r.value.thread &&
         r.value.diameter == 0.0 && !r.value.has_length && r.value.length == 0.0;
}

}  // namespace

CAD_TEST(a_screw) {
  CAD_CHECK(is("ISO 4762 M5x12", "ISO", 4762, true, 5.0, true, 12.0));
  CAD_CHECK(is("DIN 912 M3x8", "DIN", 912, true, 3.0, true, 8.0));
  CAD_CHECK(is("ISO 4017 M10x100", "ISO", 4017, true, 10.0, true, 100.0));
  // Decimals: exactly the value the digits spell.
  CAD_CHECK(is("ISO 4762 M2.5x6", "ISO", 4762, true, 2.5, true, 6.0));
  CAD_CHECK(is("ISO 4762 M1.6x4.5", "ISO", 4762, true, 1.6, true, 4.5));
  CAD_CHECK(is("ISO 4762 M0.125x0.5", "ISO", 4762, true, 0.125, true, 0.5));
  CAD_CHECK(is("ISO 1 M123456.654321x1", "ISO", 1, true, 123456.654321, true, 1.0));
}

CAD_TEST(no_length_and_no_thread) {
  CAD_CHECK(is("ISO 4032 M6", "ISO", 4032, true, 6.0, false, 0.0));       // a nut
  CAD_CHECK(is("ISO 7089 5", "ISO", 7089, false, 5.0, false, 0.0));       // a washer
  CAD_CHECK(is("ISO 2338 4x20", "ISO", 2338, false, 4.0, true, 20.0));    // a dowel pin
  CAD_CHECK(is("DIN 125 8.4", "DIN", 125, false, 8.4, false, 0.0));
  CAD_CHECK(is("ISO 999999 1", "ISO", 999999, false, 1.0, false, 0.0));
}

CAD_TEST(spaces) {
  CAD_CHECK(is("  ISO   4762  M5x12 ", "ISO", 4762, true, 5.0, true, 12.0));
  CAD_CHECK(is("ISO 7089 5 ", "ISO", 7089, false, 5.0, false, 0.0));
  // Only the space separates words: a tab is part of a word, and so is anything else.
  CAD_CHECK(fails("ISO\t4762 M5x12", E::bad_form));
  CAD_CHECK(fails("ISO 4762\tM5x12", E::bad_form));
}

CAD_TEST(bad_form) {
  CAD_CHECK(fails("", E::bad_form));
  CAD_CHECK(fails("   ", E::bad_form));
  CAD_CHECK(fails("ISO", E::bad_form));
  CAD_CHECK(fails("ISO 4762", E::bad_form));
  CAD_CHECK(fails("ISO 4762 M5 x12", E::bad_form));
  CAD_CHECK(fails("ISO 4762 M5x12 A2", E::bad_form));
  // The form is judged first: four wrong words are still bad_form.
  CAD_CHECK(fails("XYZ abc ?? !!", E::bad_form));
}

CAD_TEST(unknown_org) {
  CAD_CHECK(fails("ANSI 4762 M5x12", E::unknown_org));
  CAD_CHECK(fails("iso 4762 M5x12", E::unknown_org));
  CAD_CHECK(fails("ISOX 4762 M5x12", E::unknown_org));
  CAD_CHECK(fails("IS 4762 M5x12", E::unknown_org));
  CAD_CHECK(fails("DIN912 M3 x8", E::unknown_org));
  // Before the number and the size.
  CAD_CHECK(fails("JIS abc ??", E::unknown_org));
}

CAD_TEST(bad_number) {
  CAD_CHECK(fails("ISO 47a2 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO -4762 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO 4762.1 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO 0 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO 0912 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO 1234567 M5x12", E::bad_number));
  CAD_CHECK(fails("ISO 99999a M5x12", E::bad_number));
  // Before the size.
  CAD_CHECK(fails("DIN x ??", E::bad_number));
}

CAD_TEST(bad_size) {
  CAD_CHECK(fails("ISO 4762 M", E::bad_size));
  CAD_CHECK(fails("ISO 4762 Mx12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5x", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5x12x3", E::bad_size));
  CAD_CHECK(fails("ISO 4762 m5x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 MM5x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5X12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5x12mm", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M-5x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5.x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M.5x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5.1.2x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5,5x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M1e2x12", E::bad_size));
  // A size must be more than nothing.
  CAD_CHECK(fails("ISO 4762 M0x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5x0", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M0.000x12", E::bad_size));
  CAD_CHECK(fails("ISO 7089 0", E::bad_size));
  // At most six digits on each side of the point.
  CAD_CHECK(fails("ISO 4762 M1234567x12", E::bad_size));
  CAD_CHECK(fails("ISO 4762 M5x1.1234567", E::bad_size));
  CAD_CHECK(is("ISO 4762 M5x000012", "ISO", 4762, true, 5.0, true, 12.0));
}
