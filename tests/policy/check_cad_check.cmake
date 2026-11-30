# check_cad_check.cmake — acceptance test for T-163 (ctest cli_cad_check).
#
# Runs `cad check` on examples/bracket.part (SPEC §0, verbatim) and on variants of it written into a
# fresh scratch directory, and checks exit statuses, stdout and stderr exactly:
# - the bracket passes with the default rules (status 0, the count line only); --all prints all 27
#   results;
# - SPEC §5.5's tool in the process block: status 1 and the four corner failures;
# - --rules FILE: a project rule file applies, the part's own rule wins over it;
# - status 2 for anything that stops the check: a part or rule file that cannot be read (the part is
#   read first), that does not parse, a part that does not build, a rule error in the part;
# - usage errors (status 2, the message and the usage).
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_EXPORT=ON] [-DUSAGE_LEVELS=ON] [-DUSAGE_NAMES=ON] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_check.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/bracket.part" "${bracket}")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
# With `cad export` (T-174) the usage has one more line; tests/CMakeLists.txt passes USAGE_EXPORT once
# that task's notes exist.
if(USAGE_EXPORT)
  string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
endif()

# With `cad names` (T-180) the usage has one more line; tests/CMakeLists.txt passes USAGE_NAMES once
# that task's notes exist.
if(USAGE_NAMES)
  string(APPEND usage "       cad names [--] FILE\n")
endif()
# With `cad diff --faces` / `--checks` (T-178) the diff usage line names them; tests/CMakeLists.txt
# passes USAGE_LEVELS once that task's notes exist.
if(USAGE_LEVELS)
  string(REPLACE "cad diff [--] OLD NEW" "cad diff [--faces | --checks] [--] OLD NEW" usage "${usage}")
endif()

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

# --- the variants ---------------------------------------------------------------------------------
set(process "  process mill_3axis { stock block(100, 60, 20) }\n")
string(FIND "${bracket}" "${process}" at)
if(at LESS 0)
  message(FATAL_ERROR "the example's process line has changed")
endif()
# with(<out var> <statement>): the bracket with the process block opened up and statement added.
function(with var statement)
  string(REPLACE "${process}" "  process mill_3axis {\n    stock block(100, 60, 20)\n    ${statement}\n  }\n"
         text "${bracket}")
  set(${var} "${text}" PARENT_SCOPE)
endfunction()
with(text "tool \"1/4in endmill\" { diameter 6.35mm; reach 25mm }")
file(WRITE "${WORK}/tool.part" "${text}")
with(text "rule min_floor = 5mm")
file(WRITE "${WORK}/rule.part" "${text}")
with(text "rule min_walls = 2")
file(WRITE "${WORK}/badrule.part" "${text}")
file(WRITE "${WORK}/shop.rules" "rules mill_3axis {\n  rule min_floor = 12mm\n}\n")
file(WRITE "${WORK}/broken.rules" "rules mill_3axis {\n")
file(WRITE "${WORK}/bad.part" "part \"p\" {\n")
file(WRITE "${WORK}/deep.part"
     "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n")

set(all "")
string(APPEND all "ok   cable_slot.corner[+X-Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n")
string(APPEND all "ok   cable_slot.corner[+X-Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n")
string(APPEND all "ok   cable_slot.corner[+X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n")
string(APPEND all "ok   cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n")
string(APPEND all "ok   cable_slot.corner[-X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n")
string(APPEND all "ok   cable_slot.corner[-X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n")
string(APPEND all "ok   cable_slot.corner[-X-Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n")
string(APPEND all "ok   cable_slot.corner[-X-Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n")
string(APPEND all "ok   top_face.floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.wall[-Y]: reach 0 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.corner[+X-Y]: reach 1 >= 1 (access)\n")
string(APPEND all "ok   cable_slot.wall[+X]: reach 0 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.corner[+X+Y]: reach 1 >= 1 (access)\n")
string(APPEND all "ok   cable_slot.wall[+Y]: reach 0 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.corner[-X+Y]: reach 1 >= 1 (access)\n")
string(APPEND all "ok   cable_slot.wall[-X]: reach 0 >= 0 (access)\n")
string(APPEND all "ok   cable_slot.corner[-X-Y]: reach 1 >= 1 (access)\n")
string(APPEND all "ok   mount[1].bore: reach 1 >= 1 (access)\n")
string(APPEND all "ok   mount[1].floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   mount[2].bore: reach 1 >= 1 (access)\n")
string(APPEND all "ok   mount[2].floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   mount[3].bore: reach 1 >= 1 (access)\n")
string(APPEND all "ok   mount[3].floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   mount[4].bore: reach 1 >= 1 (access)\n")
string(APPEND all "ok   mount[4].floor: reach 1 >= 0 (access)\n")
string(APPEND all "ok   top_face.floor: floor_thickness 19 >= 1 (min_floor)\n")
string(APPEND all "ok   cable_slot.floor: floor_thickness 11 >= 1 (min_floor)\n")
string(APPEND all "ok   cable_slot.wall[-Y]: wall_thickness 24 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.corner[+X-Y]: wall_thickness 23.507 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.wall[+X]: wall_thickness 30 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.corner[+X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.wall[+Y]: wall_thickness 24 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.corner[-X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.wall[-X]: wall_thickness 30 >= 1 (min_wall)\n")
string(APPEND all "ok   cable_slot.corner[-X-Y]: wall_thickness 23.507 >= 1 (min_wall)\n")
string(APPEND all "ok   mount[1].bore: wall_thickness 7.913 >= 1 (min_wall)\n")
string(APPEND all "ok   mount[1].floor: floor_thickness 9 >= 1 (min_floor)\n")
string(APPEND all "ok   mount[2].bore: wall_thickness 7.913 >= 1 (min_wall)\n")
string(APPEND all "ok   mount[2].floor: floor_thickness 9 >= 1 (min_floor)\n")
string(APPEND all "ok   mount[3].bore: wall_thickness 7.913 >= 1 (min_wall)\n")
string(APPEND all "ok   mount[3].floor: floor_thickness 9 >= 1 (min_floor)\n")
string(APPEND all "ok   mount[4].bore: wall_thickness 7.913 >= 1 (min_wall)\n")
string(APPEND all "ok   mount[4].floor: floor_thickness 9 >= 1 (min_floor)\n")
string(APPEND all "ok   mount[1].bore & mount[2].bore & mount[3].bore & mount[4].bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n")
string(APPEND all "45 checks, 0 failed\n")

set(tool_fails "")
foreach(c "+X-Y" "+X+Y" "-X+Y" "-X-Y")
  string(APPEND tool_fails "FAIL cable_slot.corner[${c}]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")\n")
endforeach()
set(floor_fails "FAIL cable_slot.floor: floor_thickness 11 < 12 (min_floor)\n")
foreach(k 1 2 3 4)
  string(APPEND floor_fails "FAIL mount[${k}].floor: floor_thickness 9 < 12 (min_floor)\n")
endforeach()

# --- checks ---------------------------------------------------------------------------------------
run(bracket 0 "45 checks, 0 failed\n" "" ARGS check bracket.part)
run(bracket_all 0 "${all}" "" ARGS check --all bracket.part)
run(spec_tool 1 "${tool_fails}45 checks, 4 failed\n" "" ARGS check tool.part)
run(rule_file 1 "${floor_fails}45 checks, 5 failed\n" "" ARGS check --rules shop.rules bracket.part)
run(part_rule_wins 0 "45 checks, 0 failed\n" "" ARGS check --rules shop.rules -- rule.part)

# --- cannot check ---------------------------------------------------------------------------------
run(rule_error 2 "" "badrule.part:6:10: error: rule: unknown_rule\n" ARGS check --all badrule.part)
run(missing_part 2 "" "cad check: cannot read 'nope.part'\n" ARGS check nope.part)
run(missing_rules 2 "" "cad check: cannot read 'nope.rules'\n" ARGS check --rules nope.rules bracket.part)
run(missing_both 2 "" "cad check: cannot read 'nope.part'\n" ARGS check --rules nope.rules nope.part)
run(broken_rules 2 "" "broken.rules:2:1: error: expected '}'\n" ARGS check --rules broken.rules bracket.part)
run(does_not_parse 2 "" "bad.part:2:1: error: expected '}'\n" ARGS check bad.part)
run(does_not_build 2 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS check deep.part)

# --- usage ----------------------------------------------------------------------------------------
run(no_file 2 "" "cad check: no input file\n${usage}" ARGS check)
run(two_files 2 "" "cad check: more than one input file\n${usage}" ARGS check a.part b.part)
run(rules_last 2 "" "cad check: option '--rules' needs a file name\n${usage}" ARGS check a.part --rules)
run(bad_option 2 "" "cad check: unknown option '-v'\n${usage}" ARGS check -v a.part)
run(no_command 2 "" "${usage}" ARGS)

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "${text}")
endif()
message(STATUS "cli_cad_check: all checks passed")
