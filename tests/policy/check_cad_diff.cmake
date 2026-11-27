# check_cad_diff.cmake — acceptance test for T-162 (ctest cli_cad_diff).
#
# Runs `cad diff` on examples/bracket.part (SPEC §0, verbatim) and on variants of it written into a
# fresh scratch directory, and checks exit statuses, stdout and stderr exactly:
# - the plain form `cad diff OLD NEW`: changes (status 1, one line per change), no change (status 0,
#   no output), a layout-only edit (status 0: layout, comments and 8 vs 8.0 do not show), removed,
#   added, changed and moved statements; a file that does not parse or cannot be read (status 2,
#   one line on stderr); usage errors (status 2, the message and the usage);
# - the git driver form `cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE`:
#   always status 0, the header line naming PATH, then the changes, "no change in meaning", "new
#   file" / "deleted file" for /dev/null, or "cannot compare: ..." (messages name PATH, not the
#   temporary file git passes).
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_CHECK=ON] [-DUSAGE_EXPORT=ON] [-DUSAGE_LEVELS=ON] [-DUSAGE_NAMES=ON] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_diff.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/old.part" "${bracket}")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
# With `cad check` (T-163) the usage has one more line; tests/CMakeLists.txt passes USAGE_CHECK once
# that task's notes exist.
if(USAGE_CHECK)
  string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
endif()
# With `cad export` (T-174) the usage has one more line; tests/CMakeLists.txt passes USAGE_EXPORT once
# that task's notes exist.
if(USAGE_EXPORT)
  string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
endif()
string(ASCII 226 134 146 arrow)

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
# new.part: two values changed.
string(REPLACE "depth 8\n" "depth 10\n" text "${bracket}")
string(REPLACE "material \"6061-T6\"" "material \"7075-T6\"" text "${text}")
file(WRITE "${WORK}/new.part" "${text}")
set(changes "~ material \"6061-T6\" ${arrow} \"7075-T6\"\n~ op pocket \"cable_slot\": depth 8 ${arrow} 10\n")

# layout.part: the same meaning laid out differently (blank lines, a comment, 8.0, one space).
string(REPLACE "depth 8\n" "depth 8.0   # deeper later\n" text "${bracket}")
string(REPLACE "  op pocket    \"cable_slot\"" "\n\n  op pocket \"cable_slot\"" text "${text}")
file(WRITE "${WORK}/layout.part" "${text}")

# moved.part: material removed, a setup added, the hole op moved before the pocket with a new depth.
set(hole_old "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n")
string(APPEND hole_old "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n")
string(REPLACE "depth 10\n" "depth 12\n" hole_new "${hole_old}")
string(REPLACE "${hole_old}" "" text "${bracket}")
string(REPLACE "  op pocket    \"cable_slot\"" "${hole_new}  op pocket    \"cable_slot\"" text "${text}")
string(REPLACE "  material \"6061-T6\"\n" "" text "${text}")
string(REPLACE "  setup top { access +Z }\n" "  setup top { access +Z }\n  setup bottom { access -Z }\n" text "${text}")
file(WRITE "${WORK}/moved.part" "${text}")
set(moved "- material \"6061-T6\"\n+ setup bottom\n~ op hole \"mount[1..4]\": depth 10 ${arrow} 12\n")
string(APPEND moved "> op pocket \"cable_slot\" (moved)\n")

file(WRITE "${WORK}/bad.part" "part \"p\" {\n")

# --- the plain form -------------------------------------------------------------------------------
run(changes 1 "${changes}" "" ARGS diff old.part new.part)
run(same 0 "" "" ARGS diff old.part old.part)
run(layout_only 0 "" "" ARGS diff old.part layout.part)
run(moved 1 "${moved}" "" ARGS diff -- old.part moved.part)
run(does_not_parse 2 "" "bad.part:2:1: error: expected '}'\n" ARGS diff old.part bad.part)
run(cannot_read 2 "" "cad diff: cannot read 'nope.part'\n" ARGS diff nope.part old.part)
# The old side is read first: its failure is the one reported.
run(cannot_read_both 2 "" "cad diff: cannot read 'a.part'\n" ARGS diff a.part b.part)

# --- usage ----------------------------------------------------------------------------------------
run(no_files 2 "" "cad diff: expected two files\n${usage}" ARGS diff)
run(one_file 2 "" "cad diff: expected two files\n${usage}" ARGS diff old.part)
run(bad_option 2 "" "cad diff: unknown option '-x'\n${usage}" ARGS diff -x old.part new.part)
run(git_short 2 ""
    "cad diff: --git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode\n${usage}"
    ARGS diff --git old.part new.part)
run(no_command 2 "" "${usage}" ARGS)

# --- the git driver form --------------------------------------------------------------------------
run(git_changes 0 "cad diff parts/bracket.part\n${changes}" ""
    ARGS diff --git parts/bracket.part old.part 1111111 100644 new.part 2222222 100644)
run(git_same 0 "cad diff parts/bracket.part\nno change in meaning\n" ""
    ARGS diff --git parts/bracket.part old.part 1111111 100644 layout.part 2222222 100644)
run(git_new 0 "cad diff parts/bracket.part\nnew file\n" ""
    ARGS diff --git parts/bracket.part /dev/null . . new.part 2222222 100644)
run(git_deleted 0 "cad diff parts/bracket.part\ndeleted file\n" ""
    ARGS diff --git parts/bracket.part old.part 1111111 100644 /dev/null . .)
run(git_does_not_parse 0 "cad diff parts/p.part\ncannot compare: parts/p.part:2:1: error: expected '}'\n" ""
    ARGS diff --git parts/p.part old.part 1111111 100644 bad.part 2222222 100644)
run(git_cannot_read 0 "cad diff parts/p.part\ncannot compare: cannot read 'nope.part'\n" ""
    ARGS diff --git parts/p.part nope.part 1111111 100644 old.part 2222222 100644)

# --- the identity and checks levels (T-175, T-177; the program's usage since T-178) ------------------
if(USAGE_LEVELS)
  string(REPLACE "    depth 8\n" "    depth 10\n" deeper "${bracket}")
  file(WRITE "${WORK}/deeper.part" "${deeper}")
  run(faces 1 "> cable_slot.floor moved -2 Z\n" "" ARGS diff --faces old.part deeper.part)
  run(faces_same 0 "" "" ARGS diff --faces old.part old.part)
  set(checks_out "")
  foreach(corner "+X-Y" "+X+Y" "-X+Y" "-X-Y")
    string(APPEND checks_out "~ cable_slot.corner[${corner}]: corner_depth_ratio 2.667 ${arrow} 3.333 ok\n")
  endforeach()
  string(APPEND checks_out "~ cable_slot.floor: floor_thickness 11 ${arrow} 9 ok\n")
  run(checks 1 "${checks_out}" "" ARGS diff --checks old.part deeper.part)
  run(checks_same 0 "" "" ARGS diff old.part --checks old.part)
  run(both_levels 2 "" "cad diff: --faces and --checks cannot be combined\n${usage}"
      ARGS diff --faces --checks old.part deeper.part)
  run(faces_not_part 2 "" "bad.part:2:1: error: expected '}'\n" ARGS diff --faces bad.part old.part)
endif()

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "${text}")
endif()
message(STATUS "cli_cad_diff: all checks passed")
