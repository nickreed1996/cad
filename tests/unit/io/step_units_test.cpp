// step_units_test.cpp — acceptance tests for T-442: step_units in cad/io/step_units.hpp (D-066
// point 10).
//
// - our own file: millimetres, radians, the uncertainty 1e-6, the length unit's instance number;
// - every SI prefix, the inch and the foot (names in any case), degrees, a file with no angle unit, no
//   uncertainty, an uncertainty in another unit (ignored), a typed and a plain uncertainty value, an
//   uncertainty scaled by the length unit;
// - every error with the instance number it names, and the defaults left on an error.
#include "cad/io/step_units.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_parse.hpp"
#include "cad/io/step_part.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
using E = io::StepUnitsError;

namespace {

// Exact equality without -Wfloat-equal: the values are fixed by the rules, not approximations.
bool eq(double a, double b) { return !(a < b) && !(a > b); }

std::string wrap(std::string_view data) {
  return "ISO-10303-21;\nHEADER;\nFILE_NAME('x');\nENDSEC;\nDATA;\n" + std::string(data) +
         "ENDSEC;\nEND-ISO-10303-21;\n";
}

const std::string kMm = "#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n";
const std::string kRad = "#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n";

// The parsed file's views point into its text, so the text is kept with it.
struct Parsed {
  std::string text;
  io::StepData data;
};

io::StepUnits units(const std::string& data, Parsed& keep) {
  keep.text = wrap(data);
  keep.data = io::parse_step(keep.text);
  io::StepData& d = keep.data;
  CAD_CHECK(d.error == io::StepParseError::none);
  return io::step_units(d);
}

bool length_is(const std::string& unit_instance, double mm) {
  Parsed d;
  const io::StepUnits u = units(unit_instance, d);
  return u.error == E::none && eq(u.mm, mm) && u.length_unit == 10u && u.instance == 0u;
}

bool fails(const std::string& data, E e, std::uint64_t instance) {
  Parsed d;
  const io::StepUnits u = units(data, d);
  return u.error == e && u.instance == instance && eq(u.mm, 1.0) && eq(u.radian, 1.0) &&
         eq(u.uncertainty, 1e-6) && u.length_unit == 0u;
}

}  // namespace

CAD_TEST(our_own_file) {
  const cad::ops::StockBuild s = cad::ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_REQUIRE(s.error == cad::ops::StockError::none);
  std::vector<std::string> names(s.body.faces.size(), "f");
  const io::StepPart p = io::step_part_text(s.body, names, "block", "0.1.0");
  const io::StepData d = io::parse_step(p.text);
  CAD_REQUIRE(d.error == io::StepParseError::none);
  const io::StepUnits u = io::step_units(d);
  CAD_CHECK(u.error == E::none && u.instance == 0u);
  CAD_CHECK(eq(u.mm, 1.0) && eq(u.radian, 1.0) && eq(u.uncertainty, 1e-6));
  // The length unit is the instance with the LENGTH_UNIT record.
  const std::uint32_t i = io::step_find(d, u.length_unit);
  CAD_REQUIRE(i != 0xFFFFFFFFu);
  CAD_CHECK(d.records[d.instances[i].first_record].name == "LENGTH_UNIT");
}

CAD_TEST(length_units) {
  CAD_CHECK(length_is(kMm, 1.0));
  CAD_CHECK(length_is("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));\n", 1000.0));
  CAD_CHECK(length_is("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.CENTI.,.METRE.));\n", 10.0));
  CAD_CHECK(length_is("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.DECI.,.METRE.));\n", 100.0));
  CAD_CHECK(length_is("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.KILO.,.METRE.));\n", 1e6));
  CAD_CHECK(length_is("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MICRO.,.METRE.));\n", 0.001));
  // The order of the records in the complex instance does not matter.
  CAD_CHECK(length_is("#10=(NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.)LENGTH_UNIT());\n", 1.0));
  // Inch and foot by name, any case; the conversion factor is not read (here it is wrong on purpose).
  const std::string inch =
      "#10=(CONVERSION_BASED_UNIT('INCH',#12)LENGTH_UNIT()NAMED_UNIT(#13));\n"
      "#12=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(99.),#14);\n"
      "#13=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n"
      "#14=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n";
  // #14 is a second LENGTH_UNIT: the inch file has two, which is an error...
  CAD_CHECK(fails(inch, E::many_length_units, 14));
  // ...so the inch is written with its factor in a measure of no unit instance.
  const std::string inch1 =
      "#10=(CONVERSION_BASED_UNIT('inch',#12)LENGTH_UNIT()NAMED_UNIT(#13));\n"
      "#12=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(99.),$);\n"
      "#13=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n";
  CAD_CHECK(length_is(inch1, 25.4));
  CAD_CHECK(length_is("#10=(CONVERSION_BASED_UNIT('Foot',$)LENGTH_UNIT()NAMED_UNIT(*));\n", 304.8));
}

CAD_TEST(angles_and_uncertainty) {
  {
    Parsed d;
    const io::StepUnits u = units(kMm, d);
    CAD_CHECK(u.error == E::none && eq(u.radian, 1.0) && eq(u.uncertainty, 1e-6));
  }
  {
    Parsed d;
    const io::StepUnits u = units(kMm + kRad, d);
    CAD_CHECK(u.error == E::none && eq(u.radian, 1.0));
  }
  {
    Parsed d;
    const io::StepUnits u =
        units(kMm + "#11=(CONVERSION_BASED_UNIT('Degree',#20)NAMED_UNIT(*)PLANE_ANGLE_UNIT());\n"
                    "#20=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.0174),$);\n",
              d);
    CAD_CHECK(u.error == E::none && eq(u.radian, std::numbers::pi / 180.0));
  }
  {
    // In metres: the uncertainty is scaled to mm. One in another unit (#11) comes first and is skipped.
    Parsed d;
    const io::StepUnits u = units(
        "#30=UNCERTAINTY_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5),#11,'a','b');\n"
        "#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));\n" + kRad +
            "#31=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.E-07),#10,'distance_accuracy_value','');\n"
            "#32=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(5.E-03),#10,'second','');\n",
        d);
    CAD_CHECK(u.error == E::none && eq(u.mm, 1000.0));
    CAD_CHECK(eq(u.uncertainty, 2.E-07 * 1000.0));
  }
  {
    // A plain number, an integer.
    Parsed d;
    const io::StepUnits u =
        units("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.CENTI.,.METRE.));\n"
              "#31=UNCERTAINTY_MEASURE_WITH_UNIT(1,#10,'x','');\n",
              d);
    CAD_CHECK(u.error == E::none && eq(u.uncertainty, 10.0));
  }
  {
    // A sign is allowed.
    Parsed d;
    const io::StepUnits u = units(kMm + "#31=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(+2.5E-3),#10,'x','');\n", d);
    CAD_CHECK(u.error == E::none && eq(u.uncertainty, 2.5E-3));
  }
}

CAD_TEST(errors) {
  CAD_CHECK(fails("", E::no_length_unit, 0));
  CAD_CHECK(fails(kRad, E::no_length_unit, 0));
  CAD_CHECK(fails(kMm + "#12=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));\n#13=(LENGTH_UNIT()NAMED_UNIT(*));\n",
                  E::many_length_units, 12));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.NANO.,.METRE.));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.GRAM.));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.,$));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT('m',.METRE.));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(LENGTH_UNIT()NAMED_UNIT(*));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(CONVERSION_BASED_UNIT('YARD',$)LENGTH_UNIT()NAMED_UNIT(*));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(CONVERSION_BASED_UNIT('INCHES',$)LENGTH_UNIT()NAMED_UNIT(*));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails("#10=(CONVERSION_BASED_UNIT($,$)LENGTH_UNIT()NAMED_UNIT(*));\n", E::bad_length_unit, 10));
  CAD_CHECK(fails(kMm + kRad + "#12=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n",
                  E::many_angle_units, 12));
  CAD_CHECK(fails(kMm + "#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT(.MILLI.,.RADIAN.));\n",
                  E::bad_angle_unit, 11));
  CAD_CHECK(fails(kMm + "#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));\n",
                  E::bad_angle_unit, 11));
  CAD_CHECK(fails(kMm + "#11=(CONVERSION_BASED_UNIT('GRAD',$)NAMED_UNIT(*)PLANE_ANGLE_UNIT());\n",
                  E::bad_angle_unit, 11));
  CAD_CHECK(fails(kMm + "#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT());\n", E::bad_angle_unit, 11));
  CAD_CHECK(fails(kMm + "#40=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#10,'','');\n",
                  E::bad_uncertainty, 40));
  CAD_CHECK(fails(kMm + "#40=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(-1.E-3),#10,'','');\n",
                  E::bad_uncertainty, 40));
  CAD_CHECK(fails(kMm + "#40=UNCERTAINTY_MEASURE_WITH_UNIT('0.1',#10,'','');\n", E::bad_uncertainty, 40));
  CAD_CHECK(fails(kMm + "#40=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E400),#10,'','');\n",
                  E::bad_uncertainty, 40));
  // The length unit is checked before the angle unit, the angle unit before the uncertainty.
  CAD_CHECK(fails("#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT());\n#10=(LENGTH_UNIT()NAMED_UNIT(*));\n",
                  E::bad_length_unit, 10));
  CAD_CHECK(fails(kMm + "#40=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#10,'','');\n"
                        "#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT());\n",
                  E::bad_angle_unit, 11));
}
