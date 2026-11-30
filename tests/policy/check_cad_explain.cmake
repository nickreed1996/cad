# check_cad_explain.cmake — acceptance test for T-184 (ctest cli_cad_explain).
#
# Runs `cad explain` and `cad diff --geometry` on examples/bracket.part (SPEC §0, verbatim) in a fresh
# scratch directory and checks exit statuses, stdout and stderr exactly:
# - explain: a corner (created by, surface, three checks), a stock face; a name that is not a face,
#   a file that cannot be read, a part that does not build (status 1); usage errors (status 2);
# - diff --geometry: the slot 2 mm deeper (SPEC §7.1's example), the same part, combined levels.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_explain.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/bracket.part" "${bracket}")
string(REPLACE "    depth 8\n" "    depth 10\n" deeper "${bracket}")
file(WRITE "${WORK}/deeper.part" "${deeper}")
file(WRITE "${WORK}/deep.part"
     "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(ASCII 226 134 146 arrow)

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

# --- explain -----------------------------------------------------------------------------------
set(corner "cable_slot.corner[+X+Y]\n  created by: op pocket \"cable_slot\" (line 12)\n")
string(APPEND corner "  surface: cylinder, radius 3\n  checks: 4\n")
string(APPEND corner "    ok   cable_slot.corner[+X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n")
string(APPEND corner "    ok   cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n")
string(APPEND corner "    ok   cable_slot.corner[+X+Y]: reach 1 >= 1 (access)\n")
string(APPEND corner "    ok   cable_slot.corner[+X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n")
run(explain_corner 0 "${corner}" "" ARGS explain bracket.part "cable_slot.corner[+X+Y]")
run(explain_ddash 0 "${corner}" "" ARGS explain -- bracket.part "cable_slot.corner[+X+Y]")
run(explain_stock 0 "stock.bottom\n  created by: process mill_3axis (line 4)\n  surface: plane\n  checks: 0\n" ""
    ARGS explain bracket.part stock.bottom)
run(explain_no_face 1 "" "bracket.part: error: no face named 'nope'\n" ARGS explain bracket.part nope)
run(explain_cannot_read 1 "" "cad explain: cannot read 'missing.part'\n" ARGS explain missing.part x)
run(explain_does_not_build 1 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS explain deep.part f.floor)
run(explain_no_args 2 "" "cad explain: expected a file and a name\n${usage}" ARGS explain)
run(explain_one_arg 2 "" "cad explain: expected a file and a name\n${usage}" ARGS explain bracket.part)
run(explain_three_args 2 "" "cad explain: expected a file and a name\n${usage}" ARGS explain a b c)
run(explain_option 2 "" "cad explain: unknown option '--all'\n${usage}" ARGS explain --all bracket.part x)

# --- diff --geometry ---------------------------------------------------------------------------
set(geo "volume 109668.881 ${arrow} 108724.423 mm^3 (-944.458)\nmass 296.106 ${arrow} 293.556 g (-2.55)\n")
run(geometry 1 "${geo}" "" ARGS diff --geometry bracket.part deeper.part)
run(geometry_same 0 "" "" ARGS diff --geometry bracket.part bracket.part)
run(geometry_combined 2 "" "cad diff: --geometry cannot be combined with --faces or --checks\n${usage}"
    ARGS diff --geometry --faces bracket.part deeper.part)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad explain:\n  ${text}")
endif()
