# check_cad_build.cmake — acceptance test for T-147 (ctest cli_cad_build).
#
# Runs `cad build` on examples/bracket.part (SPEC §0, verbatim) and on small broken files in a fresh
# scratch directory, and checks exit statuses, stdout, stderr and the STL file exactly: the summary
# line, --names, -o (the file's header and size), usage errors (status 2), a file that cannot be read,
# a part that does not build (status 1, one line on stderr, no STL written), an STL path that cannot
# be written (status 1, the summary still printed), and that no temporary file is left behind.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_LEVELS=ON] [-DUSAGE_NAMES=ON] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_build.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(COPY "${EXAMPLE}" DESTINATION "${WORK}")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
# With `cad diff` (T-162) the usage has two more lines; tests/CMakeLists.txt passes USAGE_DIFF once
# that task's notes exist.
if(USAGE_DIFF)
  string(APPEND usage "       cad diff [--] OLD NEW\n")
  string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
endif()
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
set(summary "bracket: 23 faces, volume 109668.881 mm^3\n")
set(names "stock.bottom\nstock.side[-Y]\nstock.side[+X]\nstock.side[+Y]\nstock.side[-X]\ntop_face.floor\n")
string(APPEND names "cable_slot.floor\ncable_slot.wall[-Y]\ncable_slot.corner[+X-Y]\ncable_slot.wall[+X]\n")
string(APPEND names "cable_slot.corner[+X+Y]\ncable_slot.wall[+Y]\ncable_slot.corner[-X+Y]\ncable_slot.wall[-X]\n")
string(APPEND names "cable_slot.corner[-X-Y]\nmount[1].bore\nmount[1].floor\nmount[2].bore\nmount[2].floor\n")
string(APPEND names "mount[3].bore\nmount[3].floor\nmount[4].bore\nmount[4].floor\n")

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

# --- the bracket ----------------------------------------------------------------------------------
run(bracket 0 "${summary}" "" ARGS build bracket.part)
run(bracket_names 0 "${summary}${names}" "" ARGS build --names bracket.part)
run(bracket_stl 0 "${summary}" "" ARGS build bracket.part -o bracket.stl)
if(NOT EXISTS "${WORK}/bracket.stl")
  list(APPEND failures "bracket_stl: bracket.stl is missing")
else()
  file(SIZE "${WORK}/bracket.stl" size)
  # "cad build" in hex (file(READ) of text may add a newline at a binary boundary).
  file(READ "${WORK}/bracket.stl" head LIMIT 9 HEX)
  math(EXPR rest "(${size} - 84) % 50")
  if(NOT head STREQUAL "636164206275696c64" OR size LESS 5084 OR NOT rest EQUAL 0)
    list(APPEND failures "bracket_stl: header [${head}], size ${size}")
  endif()
  # A second build writes the same bytes (D-004), replacing the file.
  file(READ "${WORK}/bracket.stl" first HEX)
  run(bracket_stl_again 0 "${summary}" "" ARGS build -o bracket.stl -- bracket.part)
  file(READ "${WORK}/bracket.stl" second HEX)
  if(NOT first STREQUAL second)
    list(APPEND failures "bracket_stl_again: the STL changed")
  endif()
endif()

# --- usage ----------------------------------------------------------------------------------------
run(no_file 2 "" "cad build: no input file\n${usage}" ARGS build)
run(two_files 2 "" "cad build: more than one input file\n${usage}" ARGS build a.part b.part)
run(bad_option 2 "" "cad build: unknown option '-x'\n${usage}" ARGS build -x bracket.part)
run(o_last 2 "" "cad build: option '-o' needs a file name\n${usage}" ARGS build bracket.part -o)
run(no_command 2 "" "${usage}" ARGS)

# --- failures -------------------------------------------------------------------------------------
run(missing 1 "" "cad build: cannot read 'nope.part'\n" ARGS build nope.part)
file(WRITE "${WORK}/deep.part"
     "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n")
run(does_not_build 1 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS build deep.part -o deep.stl)
if(EXISTS "${WORK}/deep.stl")
  list(APPEND failures "does_not_build: deep.stl was written")
endif()
file(WRITE "${WORK}/bad.part" "part \"p\" {\n")
run(does_not_parse 1 "" "bad.part:2:1: error: expected '}'\n" ARGS build bad.part)
run(cannot_write 1 "${summary}" "cad build: cannot write 'no/such/dir/x.stl'\n"
    ARGS build bracket.part -o no/such/dir/x.stl)

# No temporary files are left behind.
file(GLOB leftovers "${WORK}/*tmp*")
if(leftovers)
  list(APPEND failures "temporary files left: ${leftovers}")
endif()

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "${text}")
endif()
message(STATUS "cli_cad_build: all checks passed")
