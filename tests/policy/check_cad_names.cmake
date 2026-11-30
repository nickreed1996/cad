# check_cad_names.cmake — acceptance test for T-180 (ctest cli_cad_names).
#
# Runs `cad names` on examples/bracket.part (SPEC §0, verbatim) in a fresh scratch directory and checks
# exit statuses, stdout and stderr exactly:
# - the bracket: the 23 names, each with the statement that created it and its line (status 0);
# - status 1: a part that cannot be read, does not parse, is not a part or does not build;
# - status 2: usage errors (the message and the usage).
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_names.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/bracket.part" "${bracket}")
file(WRITE "${WORK}/bad.part" "part \"p\" {\n")
file(WRITE "${WORK}/a.asm" "assembly \"a\" {\n}\n")
file(WRITE "${WORK}/deep.part"
     "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")

# With `cad explain` and `cad diff --geometry` (T-184) the diff line names --geometry and the usage
# has one more line; tests/CMakeLists.txt passes USAGE_EXPLAIN once that task's notes exist.
if(USAGE_EXPLAIN)
  string(REPLACE "[--faces | --checks]" "[--faces | --checks | --geometry]" usage "${usage}")
  string(APPEND usage "       cad explain [--] FILE NAME\n")
endif()

# With `cad mv` (T-188) the usage has one more line; tests/CMakeLists.txt passes USAGE_MV once that
# task's notes exist.
if(USAGE_MV)
  string(APPEND usage "       cad mv [--] FILE OLD NEW\n")
endif()

# With DXF export (T-194) the export usage line names --face; tests/CMakeLists.txt passes USAGE_DXF once
# that task's notes exist.
if(USAGE_DXF)
  string(REPLACE "cad export [-o OUT] [--] FILE" "cad export [-o OUT] [--face NAME] [--] FILE" usage "${usage}")
endif()

# With `cad merge` (T-202) the usage has one more line, the last; tests/CMakeLists.txt passes USAGE_MERGE
# once that task's notes exist.
if(USAGE_MERGE)
  string(APPEND usage "       cad merge [-o OUT] [--] BASE OURS THEIRS\n")
endif()

# With -p PATH (T-205) the merge usage line names it; tests/CMakeLists.txt passes USAGE_MERGE_PATH once
# that task's notes exist.
if(USAGE_MERGE_PATH)
  string(REPLACE "cad merge [-o OUT] [--]" "cad merge [-o OUT] [-p PATH] [--]" usage "${usage}")
endif()

# With `cad bom` (T-329) the usage has one more line, the last; tests/CMakeLists.txt passes USAGE_BOM once
# that task's notes exist.
if(USAGE_BOM)
  string(APPEND usage "       cad bom [--] FILE\n")
endif()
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

# row(<out var> <name> <origin>): the name padded to 25 characters, then the origin.
function(row var name origin)
  string(LENGTH "${name}" n)
  math(EXPR pad "25 - ${n}")
  string(REPEAT " " ${pad} spaces)
  set(${var} "${${var}}${name}${spaces}${origin}\n" PARENT_SCOPE)
endfunction()
set(table "")
foreach(n "stock.bottom" "stock.side[-Y]" "stock.side[+X]" "stock.side[+Y]" "stock.side[-X]")
  row(table "${n}" "process mill_3axis (line 4)")
endforeach()
row(table "top_face.floor" "op face_mill \"top_face\" (line 8)")
foreach(n "cable_slot.floor" "cable_slot.wall[-Y]" "cable_slot.corner[+X-Y]" "cable_slot.wall[+X]"
          "cable_slot.corner[+X+Y]" "cable_slot.wall[+Y]" "cable_slot.corner[-X+Y]" "cable_slot.wall[-X]"
          "cable_slot.corner[-X-Y]")
  row(table "${n}" "op pocket \"cable_slot\" (line 12)")
endforeach()
foreach(i 1 2 3 4)
  row(table "mount[${i}].bore" "op hole \"mount[1..4]\" (line 18)")
  row(table "mount[${i}].floor" "op hole \"mount[1..4]\" (line 18)")
endforeach()

run(bracket 0 "${table}" "" ARGS names bracket.part)
run(bracket_ddash 0 "${table}" "" ARGS names -- bracket.part)

run(cannot_read 1 "" "cad names: cannot read 'missing.part'\n" ARGS names missing.part)
run(does_not_parse 1 "" "bad.part:2:1: error: expected '}'\n" ARGS names bad.part)
run(not_a_part 1 "" "a.asm:1:1: error: not a part: cad names lists the faces of `part` files\n" ARGS names a.asm)
run(does_not_build 1 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS names deep.part)

run(no_file 2 "" "cad names: no input file\n${usage}" ARGS names)
run(two_files 2 "" "cad names: more than one input file\n${usage}" ARGS names a.part b.part)
run(unknown 2 "" "cad names: unknown option '--all'\n${usage}" ARGS names --all bracket.part)
run(dash 2 "" "cad names: unknown option '-'\n${usage}" ARGS names -)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad names:\n  ${text}")
endif()
