# check_cad_export_asm.cmake — acceptance test for T-361 (ctest cli_cad_export_asm).
#
# Runs `cad export` on assembly files in a fresh scratch directory and checks exit statuses, stdout,
# stderr and the written file (SPEC §6, D-046):
# - an assembly: one STEP file, by default beside the assembly with the extension .step, one solid per
#   instance under the instance's name, the product named after the assembly; -o names the file;
# - the parts are found from the assembly's folder, whatever the working directory is;
# - the same assembly gives the same bytes;
# - any other format is a usage error (status 2) before a file is read;
# - status 1: an assembly or a part that cannot be read or parsed, an assembly with no instance, an
#   output that cannot be written; nothing is written then;
# - a part file is still exported as a part.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>]
#              [-DUSAGE_BOM_MASS=ON] [-DUSAGE_DIFF_ASM=ON] -P check_cad_export_asm.cmake

if(NOT EXE OR NOT WORK)
  message(FATAL_ERROR "EXE and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}/sub")
set(box "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n")
string(APPEND box "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n")
string(APPEND box "    diameter 6\n    depth 10\n")
string(APPEND box "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n")
file(WRITE "${WORK}/sub/box.part" "${box}")
file(WRITE "${WORK}/sub/plate.part" "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n")
file(WRITE "${WORK}/sub/broken.part" "part \"b\" {\n")
set(head "assembly \"enclosure\" {\n  use part box from \"box.part\"\n  use part plate from \"plate.part\"\n")
file(WRITE "${WORK}/sub/e.asm"
     "${head}  instance box \"base\" at(0, 0, 0)\n  instance plate \"lid\" at(10, 10, 20)\n"
     "  instance box \"upper\" at(100, 60, 45) rotate(Z, 180deg)\n"
     "  mate coincident(base.stock.top, upper.stock.top)\n}\n")
file(WRITE "${WORK}/sub/empty.asm" "${head}}\n")
file(WRITE "${WORK}/sub/nopart.asm" "assembly \"a\" {\n  use part g from \"gone.part\"\n  instance g \"i\" at(0, 0, 0)\n}\n")
file(WRITE "${WORK}/sub/badpart.asm" "assembly \"a\" {\n  use part b from \"broken.part\"\n  instance b \"i\" at(0, 0, 0)\n}\n")
file(WRITE "${WORK}/sub/syntax.asm" "assembly \"a\" {\n")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--face NAME] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(APPEND usage "       cad mv [--] FILE OLD NEW\n")
string(APPEND usage "       cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS\n")
string(APPEND usage "       cad bom [--] FILE\n")
if(USAGE_BOM_MASS)
  string(REPLACE "cad bom [--] FILE" "cad bom [--mass] [--] FILE" usage "${usage}")
endif()
# With `cad render` (T-412) the usage gains its last line; tests/CMakeLists.txt passes USAGE_RENDER
# once that task's notes exist.
if(USAGE_RENDER)
  string(APPEND usage "       cad render [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE\n")
endif()
# With `cad render --diff` (T-429, D-064) the render line names the option.
if(USAGE_RENDER_DIFF)
  string(REPLACE "cad render [-o OUT.png]" "cad render [--diff OLD] [-o OUT.png]" usage "${usage}")
endif()
if(USAGE_DIFF_ASM)
  string(REPLACE "[--faces | --checks | --geometry] [--] OLD NEW"
                 "[--faces | --checks | --geometry] [--asm FILE]... [--] OLD NEW" usage "${usage}")
endif()

# run(<name> <dir under WORK> <expected status> <expected stdout> <expected stderr> ARGS <args...>)
function(run name dir want_rc want_out want_err)
  cmake_parse_arguments(R "" "" "ARGS" ${ARGN})
  execute_process(COMMAND ${launcher} "${EXE}" ${R_ARGS}
                  WORKING_DIRECTORY "${WORK}/${dir}"
                  RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(NOT rc STREQUAL "${want_rc}")
    list(APPEND failures "${name}: status ${rc}, want ${want_rc} (stderr: ${err})")
  endif()
  if(NOT out STREQUAL "${want_out}")
    list(APPEND failures "${name}: stdout [${out}], want [${want_out}]")
  endif()
  if(NOT err STREQUAL "${want_err}")
    list(APPEND failures "${name}: stderr [${err}], want [${want_err}]")
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

# count(<text> <what> <out var>): how often <what> occurs in <text>.
function(count text what var)
  string(LENGTH "${text}" before)
  string(REPLACE "${what}" "" rest "${text}")
  string(LENGTH "${rest}" after)
  string(LENGTH "${what}" len)
  math(EXPR n "(${before} - ${after}) / ${len}")
  set(${var} ${n} PARENT_SCOPE)
endfunction()

# The default output: beside the assembly, extension .step.
run(default sub 0 "enclosure: wrote e.step\n" "" ARGS export e.asm)
if(NOT EXISTS "${WORK}/sub/e.step")
  list(APPEND failures "default: sub/e.step was not written")
else()
  file(READ "${WORK}/sub/e.step" step)
  count("${step}" "MANIFOLD_SOLID_BREP(" solids)
  count("${step}" "=PRODUCT('enclosure','enclosure'" products)
  count("${step}" "CYLINDRICAL_SURFACE(" cylinders)
  if(NOT solids EQUAL 3 OR NOT products EQUAL 1 OR NOT cylinders EQUAL 2)
    list(APPEND failures "default: ${solids} solids, ${products} products, ${cylinders} cylinders; want 3, 1, 2")
  endif()
  string(FIND "${step}" "MANIFOLD_SOLID_BREP('base'," at_base)
  string(FIND "${step}" "MANIFOLD_SOLID_BREP('lid'," at_lid)
  string(FIND "${step}" "MANIFOLD_SOLID_BREP('upper'," at_upper)
  if(at_base LESS 0 OR NOT at_lid GREATER at_base OR NOT at_upper GREATER at_lid)
    list(APPEND failures "default: the solids base, lid, upper are not there in that order")
  endif()
  if(NOT step MATCHES "^ISO-10303-21;\n" OR NOT step MATCHES "END-ISO-10303-21;\n$")
    list(APPEND failures "default: not a whole STEP file")
  endif()
endif()

# -o names the file; from the folder above the parts are still found, and the bytes are the same.
file(MAKE_DIRECTORY "${WORK}/out")
run(named . 0 "enclosure: wrote out/a.stp\n" "" ARGS export -o out/a.stp sub/e.asm)
run(ddash . 0 "enclosure: wrote out/b.step\n" "" ARGS export -o out/b.step -- sub/e.asm)
if(EXISTS "${WORK}/out/a.stp" AND EXISTS "${WORK}/out/b.step" AND EXISTS "${WORK}/sub/e.step")
  file(READ "${WORK}/out/a.stp" a)
  file(READ "${WORK}/out/b.step" b)
  file(READ "${WORK}/sub/e.step" e)
  if(NOT a STREQUAL b OR NOT a STREQUAL e)
    list(APPEND failures "named: the three exports of one assembly differ")
  endif()
else()
  list(APPEND failures "named: out/a.stp or out/b.step was not written")
endif()

# Only STEP: said before any file is read (missing.asm does not exist).
run(stl sub 2 "" "cad export: an assembly is exported as STEP only\n${usage}" ARGS export e.asm -o e.stl)
run(obj sub 2 "" "cad export: an assembly is exported as STEP only\n${usage}" ARGS export missing.asm -o e.obj)
run(threemf sub 2 "" "cad export: an assembly is exported as STEP only\n${usage}" ARGS export -o e.3mf e.asm)
run(dxf sub 2 "" "cad export: an assembly is exported as STEP only\n${usage}" ARGS export --face base.stock.top -o e.dxf e.asm)
foreach(f e.stl e.obj e.3mf e.dxf)
  if(EXISTS "${WORK}/sub/${f}")
    list(APPEND failures "${f} was written")
  endif()
endforeach()

# What stops it: status 1, one line, no file.
run(cannot_read sub 1 "" "cad export: cannot read 'missing.asm'\n" ARGS export missing.asm)
run(does_not_parse sub 1 "" "syntax.asm:2:1: error: expected '}'\n" ARGS export syntax.asm)
run(no_instance sub 1 "" "empty.asm:1:1: error: nothing to export: the assembly has no instance\n" ARGS export empty.asm)
run(part_missing sub 1 "" "nopart.asm:2:3: error: use: cannot read 'gone.part'\n" ARGS export nopart.asm)
run(part_missing_above . 1 "" "sub/nopart.asm:2:3: error: use: cannot read 'sub/gone.part'\n" ARGS export sub/nopart.asm)
run(part_broken sub 1 "" "broken.part:2:1: error: expected '}'\n" ARGS export badpart.asm)
run(cannot_write sub 1 "" "cad export: cannot write 'no/such/dir/x.step'\n" ARGS export e.asm -o no/such/dir/x.step)
foreach(f missing.step syntax.step empty.step nopart.step badpart.step)
  if(EXISTS "${WORK}/sub/${f}")
    list(APPEND failures "${f} was written")
  endif()
endforeach()

# A part is still exported as a part.
run(part sub 0 "plate: wrote plate.step\n" "" ARGS export plate.part)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad export (assembly):\n  ${text}")
endif()
