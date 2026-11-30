# check_cad_bom.cmake — acceptance test for T-329 (ctest cli_cad_bom).
#
# Runs `cad bom` in a fresh scratch directory and checks exit statuses, stdout and stderr exactly:
# - an assembly: its bill of materials (status 0), with and without `--`;
# - status 1: a file that cannot be read, does not parse, is not an assembly, has a bad use or a
#   bad instance statement;
# - status 2: usage errors (the message and the usage).
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>] -P check_cad_bom.cmake

if(NOT EXE OR NOT WORK)
  message(FATAL_ERROR "EXE and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(WRITE "${WORK}/enclosure.asm"
     "assembly \"enclosure\" {\n"
     "  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"
     "  use part lid from \"lid.part\"\n"
     "\n"
     "  instance lid \"top\" at(0, 0, 40)\n"
     "  instance bracket \"left\" at(0, 0, 0)\n"
     "  instance bracket \"right\" at(200, 0, 0) rotate(Z, 180deg)\n"
     "}\n")
file(WRITE "${WORK}/bad.asm" "assembly \"a\" {\n")
file(WRITE "${WORK}/p.part" "part \"p\" {\n  units mm\n}\n")
file(WRITE "${WORK}/use.asm" "assembly \"a\" {\n  use part a from \"a.step\"\n}\n")
file(WRITE "${WORK}/inst.asm" "assembly \"a\" {\n  use part a from \"a.part\"\n  instance b \"i\" at(0, 0, 0)\n}\n")
file(WRITE "${WORK}/-x.asm" "assembly \"a\" {\n}\n")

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
# With `cad bom --mass` (T-349) the bom usage line names the option; tests/CMakeLists.txt passes
# USAGE_BOM_MASS once that task's notes exist.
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
# With `cad diff --asm` (T-353) the diff usage line names the option; tests/CMakeLists.txt passes
# USAGE_DIFF_ASM once that task's notes exist.
if(USAGE_DIFF_ASM)
  string(REPLACE "[--faces | --checks | --geometry] [--] OLD NEW"
                 "[--faces | --checks | --geometry] [--asm FILE]... [--] OLD NEW" usage "${usage}")
endif()

# run(<name> <expected status> <expected stdout> <expected stderr> ARGS <args...>)
function(run name want_rc want_out want_err)
  cmake_parse_arguments(R "" "" "ARGS" ${ARGN})
  execute_process(COMMAND ${launcher} "${EXE}" ${R_ARGS}
                  WORKING_DIRECTORY "${WORK}"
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

set(bill "qty  part     file                rev   instances\n")
string(APPEND bill "2    bracket  parts/bracket.part  v1.2  left, right\n")
string(APPEND bill "1    lid      lid.part            -     top\n")
string(APPEND bill "3 instances of 2 parts\n")
set(none "qty  part  file  rev  instances\n0 instances of 0 parts\n")

run(enclosure 0 "${bill}" "" ARGS bom enclosure.asm)
run(enclosure_ddash 0 "${bill}" "" ARGS bom -- enclosure.asm)
run(dash_file 0 "${none}" "" ARGS bom -- -x.asm)

run(cannot_read 1 "" "cad bom: cannot read 'missing.asm'\n" ARGS bom missing.asm)
run(does_not_parse 1 "" "bad.asm:2:1: error: expected '}'\n" ARGS bom bad.asm)
run(not_an_assembly 1 "" "p.part:1:1: error: not an assembly: cad bom lists the parts of `assembly` files\n" ARGS bom p.part)
run(bad_use 1 "" "use.asm:2:3: error: use: bad_path\n" ARGS bom use.asm)
run(bad_instance 1 "" "inst.asm:3:3: error: instance: unknown_part\n" ARGS bom inst.asm)

run(no_file 2 "" "cad bom: no input file\n${usage}" ARGS bom)
run(two_files 2 "" "cad bom: more than one input file\n${usage}" ARGS bom a.asm b.asm)
run(unknown 2 "" "cad bom: unknown option '--all'\n${usage}" ARGS bom --all enclosure.asm)
run(dash 2 "" "cad bom: unknown option '-x.asm'\n${usage}" ARGS bom -x.asm)

# `cad bom --mass` (T-349): the bill with each part's material and mass, read from the part files
# beside the assembly, whatever the working directory is.
if(USAGE_BOM_MASS)
  file(MAKE_DIRECTORY "${WORK}/m/parts")
  file(WRITE "${WORK}/m/steel.part"
       "part \"p\" {\n  units mm\n  material \"1018 steel\"\n  process mill_3axis { stock block(100, 10, 10) }\n}\n")
  file(WRITE "${WORK}/m/parts/bare.part"
       "part \"p\" {\n  units mm\n  process mill_3axis { stock block(30, 10, 10) }\n}\n")
  file(WRITE "${WORK}/m/e.asm"
       "assembly \"e\" {\n  use part steel from \"steel.part\" rev \"v2\"\n  use part bare from \"parts/bare.part\"\n"
       "  instance steel \"left\" at(0, 0, 0)\n  instance steel \"right\" at(200, 0, 0)\n"
       "  instance bare \"shim\" at(0, 0, 0)\n}\n")
  file(WRITE "${WORK}/m/gone.asm" "assembly \"e\" {\n  use part g from \"gone.part\"\n}\n")
  file(WRITE "${WORK}/m/--mass" "assembly \"a\" {\n}\n")
  set(massbill "qty  part   file             rev  material    mass     instances\n")
  string(APPEND massbill "2    steel  steel.part       v2   1018 steel  157.4 g  left, right\n")
  string(APPEND massbill "1    bare   parts/bare.part  -    -           -        shim\n")
  string(APPEND massbill "3 instances of 2 parts\n")
  string(APPEND massbill "mass 157.4 g, 1 row without a mass\n")
  set(plainbill "qty  part   file             rev  instances\n")
  string(APPEND plainbill "2    steel  steel.part       v2   left, right\n")
  string(APPEND plainbill "1    bare   parts/bare.part  -    shim\n")
  string(APPEND plainbill "3 instances of 2 parts\n")
  run(mass 0 "${massbill}" "" ARGS bom --mass m/e.asm)
  run(mass_after 0 "${massbill}" "" ARGS bom m/e.asm --mass)
  run(mass_ddash 0 "${massbill}" "" ARGS bom --mass -- m/e.asm)
  # Without the option no part file is opened: the plain bill, also when a part file is missing.
  run(mass_not_asked 0 "${plainbill}" "" ARGS bom m/e.asm)
  run(plain_missing_part 0 "qty  part  file  rev  instances\n0 instances of 0 parts\n" "" ARGS bom m/gone.asm)
  run(mass_missing_part 1 "" "m/gone.asm:2:3: error: use: cannot read 'm/gone.part'\n" ARGS bom --mass m/gone.asm)
  run(mass_cannot_read 1 "" "cad bom: cannot read 'missing.asm'\n" ARGS bom --mass missing.asm)
  run(mass_no_parts 0 "qty  part  file  rev  material  mass  instances\n0 instances of 0 parts\nmass 0 g\n" ""
      ARGS bom --mass -- -x.asm)
  # After `--` the argument is a file, even one named like the option.
  run(file_named_mass 0 "${none}" "" ARGS bom -- m/--mass)
  run(mass_no_file 2 "" "cad bom: no input file\n${usage}" ARGS bom --mass)
  run(mass_typo 2 "" "cad bom: unknown option '--masses'\n${usage}" ARGS bom --masses m/e.asm)
endif()

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad bom:\n  ${text}")
endif()
