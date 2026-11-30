# check_cad_mv.cmake — acceptance test for T-188 (ctest cli_cad_mv).
#
# Runs `cad mv` on a copy of examples/bracket.part (SPEC §0, verbatim) in a fresh scratch directory,
# then the diffs against the original (SPEC §3.5, D-013):
# - `cad mv bracket.part cable_slot wire_slot`: status 0, the one line, the file with the new name and
#   the `was` record and nothing else changed;
# - `cad diff` reports one renamed op; `--faces` and `--checks` report nothing (status 0);
# - refusals leave the file as it was: no op of that name, an invalid or taken name (status 1); a file
#   that cannot be read (status 1); usage errors (status 2).
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] -P check_cad_mv.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/old.part" "${bracket}")
file(WRITE "${WORK}/bracket.part" "${bracket}")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(APPEND usage "       cad mv [--] FILE OLD NEW\n")

# With DXF export (T-194) the export usage line names --face; tests/CMakeLists.txt passes USAGE_DXF once
# that task's notes exist.
if(USAGE_DXF)
  string(REPLACE "cad export [-o OUT] [--] FILE" "cad export [-o OUT] [--face NAME] [--] FILE" usage "${usage}")
endif()
string(ASCII 226 134 146 arrow)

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

# expect_file(<name> <expected contents>)
function(expect_file name want)
  file(READ "${WORK}/bracket.part" got)
  if(NOT got STREQUAL "${want}")
    list(APPEND failures "${name}: bracket.part is [${got}]")
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

# --- refusals first: the file stays as it was ------------------------------------------------------
run(no_op 1 "" "bracket.part: error: no op named 'slot'\n" ARGS mv bracket.part slot wire_slot)
run(bad_name 1 "" "bracket.part: error: 'Wire' is not a valid op name\n" ARGS mv bracket.part cable_slot Wire)
run(taken 1 "" "bracket.part: error: an op named 'mount' already exists\n" ARGS mv bracket.part cable_slot mount)
run(same 1 "" "bracket.part: error: the new name is the old name\n" ARGS mv bracket.part cable_slot cable_slot)
expect_file(refusals "${bracket}")
run(cannot_read 1 "" "cad mv: cannot read 'missing.part'\n" ARGS mv missing.part a b)
run(two_args 2 "" "cad mv: expected a file, the old name and the new name\n${usage}" ARGS mv bracket.part cable_slot)
run(option 2 "" "cad mv: unknown option '-f'\n${usage}" ARGS mv -f bracket.part cable_slot wire_slot)

# --- the rename ------------------------------------------------------------------------------------
run(rename 0 "renamed op pocket \"cable_slot\" to \"wire_slot\"\n" "" ARGS mv bracket.part cable_slot wire_slot)
string(REPLACE "  op pocket    \"cable_slot\" {\n" "  op pocket    \"wire_slot\" {\n    was \"cable_slot\"\n"
       renamed "${bracket}")
expect_file(rename "${renamed}")

# --- the diffs see a rename ------------------------------------------------------------------------
run(diff_source 1 "~ op pocket \"cable_slot\" ${arrow} pocket \"wire_slot\" (renamed)\n" "" ARGS diff old.part bracket.part)
run(diff_faces 0 "" "" ARGS diff --faces old.part bracket.part)
run(diff_checks 0 "" "" ARGS diff --checks old.part bracket.part)
run(diff_geometry 0 "" "" ARGS diff --geometry old.part bracket.part)

# --- a second rename stacks the record ----------------------------------------------------------
run(again 0 "renamed op pocket \"wire_slot\" to \"cable_tray\"\n" "" ARGS mv -- bracket.part wire_slot cable_tray)
string(REPLACE "  op pocket    \"cable_slot\" {\n"
       "  op pocket    \"cable_tray\" {\n    was \"wire_slot\"\n    was \"cable_slot\"\n" twice "${bracket}")
expect_file(again "${twice}")
run(diff_twice 1 "~ op pocket \"cable_slot\" ${arrow} pocket \"cable_tray\" (renamed)\n" "" ARGS diff old.part bracket.part)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad mv:\n  ${text}")
endif()
