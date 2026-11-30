# check_cad_merge.cmake — acceptance test for T-202 (ctest cli_cad_merge).
#
# Runs `cad merge BASE OURS THEIRS` on edits of examples/bracket.part (SPEC §0, verbatim) in a fresh
# scratch directory (SPEC §7.2, §7.4.1; docs/algorithms/merge.md):
# - ours made the pocket deeper, theirs gave it wider corners: status 0, nothing printed, OURS holds
#   the canonical text with both edits; with -o OUT the result goes there and OURS is not touched;
# - both changed the pocket's depth: status 1, the conflict line and the count, OURS not touched;
# - ours made the pocket deeper, theirs its corners tighter, and together the corner check fails:
#   status 1, one semantic conflict line per corner, OURS not touched; a merge whose result does not
#   build (two ops end up with one name): status 1 with the build's error line;
# - a file that cannot be read or parsed: status 2; usage errors: status 2 with the usage.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_DXF=ON] [-DUSAGE_MERGE_PATH=ON] -P check_cad_merge.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(APPEND usage "       cad mv [--] FILE OLD NEW\n")
string(APPEND usage "       cad merge [-o OUT] [--] BASE OURS THEIRS\n")
if(USAGE_DXF)
  string(REPLACE "cad export [-o OUT] [--] FILE" "cad export [-o OUT] [--face NAME] [--] FILE" usage "${usage}")
endif()
string(ASCII 226 134 146 arrow)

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

# expect_file(<name> <file> <expected contents>)
function(expect_file name file want)
  file(READ "${WORK}/${file}" got)
  if(NOT got STREQUAL "${want}")
    list(APPEND failures "${name}: ${file} is [${got}]")
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

# The bracket with the pocket's depth and corner radius changed (the pocket is the only op with
# "depth 8" and "corner_radius 3").
function(variant out depth radius)
  string(REPLACE "depth 8" "depth ${depth}" text "${bracket}")
  string(REPLACE "corner_radius 3 " "corner_radius ${radius} " text "${text}")
  set(${out} "${text}" PARENT_SCOPE)
endfunction()

variant(deeper 10 3)
variant(wider 8 4)
variant(both 10 4)
variant(deepest 12 3)
variant(deep14 14 3)
variant(tight 8 1.6)
if(deeper STREQUAL bracket OR wider STREQUAL bracket)
  message(FATAL_ERROR "examples/bracket.part no longer has `depth 8` and `corner_radius 3 `")
endif()

# The canonical text of the bracket with both edits: what a clean merge must write.
file(WRITE "${WORK}/want.part" "${both}")
execute_process(COMMAND ${launcher} "${EXE}" fmt want.part WORKING_DIRECTORY "${WORK}" RESULT_VARIABLE rc)
if(NOT rc STREQUAL "0")
  message(FATAL_ERROR "cad fmt want.part failed: ${rc}")
endif()
file(READ "${WORK}/want.part" want)

file(WRITE "${WORK}/base.part" "${bracket}")
file(WRITE "${WORK}/theirs.part" "${wider}")

# --- a clean merge: the result replaces OURS, nothing is printed -----------------------------------
file(WRITE "${WORK}/ours.part" "${deeper}")
run(clean 0 "" "" ARGS merge base.part ours.part theirs.part)
expect_file(clean ours.part "${want}")
expect_file(clean_base base.part "${bracket}")
expect_file(clean_theirs theirs.part "${wider}")

# Merging the same again changes nothing (ours already holds both edits).
run(again 0 "" "" ARGS merge base.part ours.part theirs.part)
expect_file(again ours.part "${want}")

# --- -o: the result goes to OUT, OURS stays ----------------------------------------------------------
file(WRITE "${WORK}/ours.part" "${deeper}")
run(dash_o 0 "" "" ARGS merge -o out.part -- base.part ours.part theirs.part)
expect_file(dash_o out.part "${want}")
expect_file(dash_o_ours ours.part "${deeper}")

# --- a conflict: both changed the pocket's depth -------------------------------------------------------
file(WRITE "${WORK}/deepest.part" "${deepest}")
run(conflict 1 ""
    "conflict (parameter): op pocket \"cable_slot\": depth 8 ${arrow} ours: 10, theirs: 12\ncad merge: 1 conflict in ours.part\n"
    ARGS merge base.part ours.part deepest.part)
expect_file(conflict ours.part "${deeper}")
file(REMOVE "${WORK}/out.part")
run(conflict_o 1 ""
    "conflict (parameter): op pocket \"cable_slot\": depth 8 ${arrow} ours: 10, theirs: 12\ncad merge: 1 conflict in ours.part\n"
    ARGS merge -o out.part base.part ours.part deepest.part)
if(EXISTS "${WORK}/out.part")
  list(APPEND failures "conflict_o: out.part was written")
endif()

# --- a semantic conflict: each edit passes the checks, the two together do not ----------------------
file(WRITE "${WORK}/ours.part" "${deep14}")
file(WRITE "${WORK}/tight.part" "${tight}")
set(semantic "")
foreach(corner "+X-Y" "+X+Y" "-X+Y" "-X-Y")
  string(APPEND semantic
         "conflict (semantic): FAIL cable_slot.corner[${corner}]: corner_depth_ratio 8.75 > 8 (max_depth_to_radius)\n")
endforeach()
run(semantic 1 "" "${semantic}cad merge: semantic conflict in ours.part\n" ARGS merge base.part ours.part tight.part)
expect_file(semantic ours.part "${deep14}")
file(REMOVE "${WORK}/out.part")
run(semantic_o 1 "" "${semantic}cad merge: semantic conflict in ours.part\n" ARGS merge -o out.part base.part ours.part tight.part)
if(EXISTS "${WORK}/out.part")
  list(APPEND failures "semantic_o: out.part was written")
endif()

# The merged part does not build: theirs renamed the pocket to rib (with the record), ours added a
# new op called rib. The statements merge; the build refuses two ops with one name. The error line
# names the file the result would have gone to and the line in the merged text.
string(REPLACE "  op pocket    \"cable_slot\" {\n" "  op pocket    \"rib\" {\n    was \"cable_slot\"\n" renamed "${bracket}")
string(FIND "${bracket}" "}" last REVERSE)
string(SUBSTRING "${bracket}" 0 ${last} head)
set(added "${head}  op pocket \"rib\" {\n    setup top\n    profile rect(center: (50, 10), size: (10, 4))\n    depth 2\n    corner_radius 1.6\n  }\n}\n")
if(renamed STREQUAL bracket)
  message(FATAL_ERROR "examples/bracket.part no longer has the cable_slot line as written")
endif()
file(WRITE "${WORK}/added.part" "${added}")
file(WRITE "${WORK}/renamed.part" "${renamed}")
run(no_build 1 ""
    "conflict (semantic): the merged part does not build\nout.part:29:3: error: op: duplicate\ncad merge: semantic conflict in added.part\n"
    ARGS merge -o out.part base.part added.part renamed.part)
if(EXISTS "${WORK}/out.part")
  list(APPEND failures "no_build: out.part was written")
endif()
expect_file(no_build added.part "${added}")

# --- -p PATH (T-205): the name the summary lines and the build error use, as git's driver passes it ---
if(USAGE_MERGE_PATH)
  file(WRITE "${WORK}/ours.part" "${deeper}")
  run(path_conflict 1 ""
      "conflict (parameter): op pocket \"cable_slot\": depth 8 ${arrow} ours: 10, theirs: 12\ncad merge: 1 conflict in parts/bracket.part\n"
      ARGS merge -p parts/bracket.part base.part ours.part deepest.part)
  file(WRITE "${WORK}/ours.part" "${deep14}")
  run(path_semantic 1 "" "${semantic}cad merge: semantic conflict in parts/bracket.part\n"
      ARGS merge -p parts/bracket.part base.part ours.part tight.part)
  run(path_no_build 1 ""
      "conflict (semantic): the merged part does not build\nparts/bracket.part:29:3: error: op: duplicate\ncad merge: semantic conflict in parts/bracket.part\n"
      ARGS merge -o out.part -p parts/bracket.part base.part added.part renamed.part)
  # A clean merge with -p still writes OURS (the path is only a name).
  file(WRITE "${WORK}/ours.part" "${deeper}")
  run(path_clean 0 "" "" ARGS merge -p parts/bracket.part base.part ours.part theirs.part)
  expect_file(path_clean ours.part "${want}")
  run(path_needs 2 "" "cad merge: option '-p' needs a path\n${usage}" ARGS merge base.part ours.part theirs.part -p)
  file(WRITE "${WORK}/ours.part" "${deep14}")
endif()

# --- files that cannot be read or parsed ---------------------------------------------------------------
run(no_base 2 "" "cad merge: cannot read 'missing.part'\n" ARGS merge missing.part ours.part theirs.part)
run(no_theirs 2 "" "cad merge: cannot read 'missing.part'\n" ARGS merge base.part ours.part missing.part)
file(WRITE "${WORK}/broken.part" "part \"bracket\" {\n  units mm\n}\n}\n")
run(broken 2 "" "broken.part:4:1: error: expected end of file\n" ARGS merge base.part ours.part broken.part)
expect_file(broken ours.part "${deep14}")

# --- usage errors ------------------------------------------------------------------------------------
run(two_files 2 "" "cad merge: expected the base, ours and theirs files\n${usage}" ARGS merge base.part ours.part)
run(option 2 "" "cad merge: unknown option '-f'\n${usage}" ARGS merge -f base.part ours.part theirs.part)
run(o_needs 2 "" "cad merge: option '-o' needs a file name\n${usage}" ARGS merge base.part ours.part theirs.part -o)

if(failures)
  list(JOIN failures "\n  " text)
  message(FATAL_ERROR "cad merge end-to-end test failed:\n  ${text}")
endif()
message(STATUS "cad merge end-to-end test passed")
