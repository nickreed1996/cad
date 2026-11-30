# check_cad_fmt.cmake — acceptance test for T-043 (ctest cli_cad_fmt).
#
# Runs the `cad` program on files in a fresh scratch directory and checks exit statuses, stdout,
# stderr and the files afterwards exactly: usage errors (status 2), --version, formatting files in
# place, --check (status 1, names on stdout, files untouched), parse and read errors (status 1, one
# line on stderr, the other files still handled), standard input, "--", and that no temporary file is
# left behind.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_BUILD=ON] [-DUSAGE_DIFF=ON] [-DUSAGE_CHECK=ON] [-DUSAGE_EXPORT=ON]
#              [-DUSAGE_LEVELS=ON] [-DUSAGE_NAMES=ON] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_fmt.cmake

if(NOT EXE OR NOT WORK)
  message(FATAL_ERROR "EXE and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n")
# With `cad build` (T-147) the usage has a second line; tests/CMakeLists.txt passes USAGE_BUILD once
# that task's notes exist.
if(USAGE_BUILD)
  string(APPEND usage "       cad build [--names] [-o OUT.stl] [--] FILE\n")
endif()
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
set(unformatted "part  { a\n     b 1 }")
set(formatted "part {\n  a\n  b 1\n}\n")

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

# run(<name> <expected status> <expected stdout> <expected stderr> [INPUT <file>] ARGS <args...>)
function(run name want_rc want_out want_err)
  cmake_parse_arguments(R "" "INPUT" "ARGS" ${ARGN})
  set(extra "")
  if(R_INPUT)
    set(extra INPUT_FILE "${R_INPUT}")
  endif()
  execute_process(COMMAND ${launcher} "${EXE}" ${R_ARGS}
                  WORKING_DIRECTORY "${WORK}" ${extra}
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

function(expect_file name path want)
  if(NOT EXISTS "${WORK}/${path}")
    list(APPEND failures "${name}: ${path} is missing")
  else()
    file(READ "${WORK}/${path}" got)
    if(NOT got STREQUAL "${want}")
      list(APPEND failures "${name}: ${path} is [${got}], want [${want}]")
    endif()
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

# --- usage --------------------------------------------------------------------------------------
run(no_command 2 "" "${usage}" ARGS)
run(unknown_command 2 "" "cad: unknown command 'bogus'\n${usage}" ARGS bogus)
run(unknown_option 2 "" "cad fmt: unknown option '--bogus'\n${usage}" ARGS fmt a.part --bogus)
execute_process(COMMAND ${launcher} "${EXE}" --version RESULT_VARIABLE rc OUTPUT_VARIABLE out)
if(NOT rc EQUAL 0 OR NOT out MATCHES "^cad [0-9]+\\.[0-9]+\\.[0-9]+[^\n]*\n$")
  list(APPEND failures "version: status ${rc}, stdout [${out}]")
endif()

# --- files --------------------------------------------------------------------------------------
file(WRITE "${WORK}/a.part" "${unformatted}")
file(WRITE "${WORK}/b.part" "${formatted}")
file(WRITE "${WORK}/bad.part" "part {\n")

run(check_finds_a 1 "a.part\n" "" ARGS fmt --check a.part b.part)
expect_file(check_finds_a a.part "${unformatted}")
run(check_clean 0 "" "" ARGS fmt b.part --check)

run(format_in_place 0 "" "" ARGS fmt a.part b.part)
expect_file(format_in_place a.part "${formatted}")
expect_file(format_in_place b.part "${formatted}")
run(check_after 0 "" "" ARGS fmt --check a.part)

# A bad file and a missing file are reported; the files after them are still formatted.
file(WRITE "${WORK}/c.part" "${unformatted}")
run(errors_continue 1 "" "bad.part:2:1: error: expected '}'\ncad fmt: cannot read 'missing.part'\n"
    ARGS fmt bad.part missing.part c.part)
expect_file(errors_continue bad.part "part {\n")
expect_file(errors_continue c.part "${formatted}")

# After "--" a name starting with '-' is a file.
file(WRITE "${WORK}/-d.part" "${unformatted}")
run(double_dash 0 "" "" ARGS fmt -- -d.part)
expect_file(double_dash -d.part "${formatted}")

# Comments and CRLF go through the formatter unchanged in meaning.
file(WRITE "${WORK}/e.part" "# head\r\npart { # opens\r\n  a\r\n}\r\n")
run(comments 0 "" "" ARGS fmt e.part)
expect_file(comments e.part "# head\npart {  # opens\n  a\n}\n")

# --- standard input -----------------------------------------------------------------------------
file(WRITE "${WORK}/in_unformatted.txt" "${unformatted}")
file(WRITE "${WORK}/in_formatted.txt" "${formatted}")
file(WRITE "${WORK}/in_bad.txt" "part {\n")
run(stdin_format 0 "${formatted}" "" INPUT "${WORK}/in_unformatted.txt" ARGS fmt)
run(stdin_check_dirty 1 "<stdin>\n" "" INPUT "${WORK}/in_unformatted.txt" ARGS fmt --check)
run(stdin_check_clean 0 "" "" INPUT "${WORK}/in_formatted.txt" ARGS fmt --check)
run(stdin_error 1 "" "<stdin>:2:1: error: expected '}'\n" INPUT "${WORK}/in_bad.txt" ARGS fmt)

# --- no temporary files left --------------------------------------------------------------------
file(GLOB leftovers "${WORK}/*.fmt-tmp")
if(leftovers)
  list(APPEND failures "temporary files left: ${leftovers}")
endif()

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "cli_cad_fmt failed:\n${text}")
endif()
