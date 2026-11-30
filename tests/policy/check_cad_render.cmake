# check_cad_render.cmake — acceptance test for T-412 (ctest cli_cad_render).
#
# Runs `cad render` on examples/bracket.part (SPEC §0, verbatim) in a fresh scratch directory and
# checks exit statuses, stdout, stderr and the files written (D-058):
# - the default output (bracket.png next to the part): a PNG 800 x 800, the same bytes on a second run;
# - -o, --view, --size: a 64 x 64 PNG, another image for another view, the same bytes for the same
#   options, ".PNG" accepted, options after "--" taken as the file;
# - status 1: a part that cannot be read, does not parse, does not build (no file written), an output
#   that cannot be written (nothing on stdout);
# - status 2: usage errors, each with its message and the usage.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              [-DLAUNCHER=<cmd|arg|...>] -P check_cad_render.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" bracket)
file(WRITE "${WORK}/bracket.part" "${bracket}")
file(WRITE "${WORK}/bad.part" "part \"p\" {\n")
file(WRITE "${WORK}/deep.part"
     "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--asm FILE]... [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--face NAME] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(APPEND usage "       cad mv [--] FILE OLD NEW\n")
string(APPEND usage "       cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS\n")
string(APPEND usage "       cad bom [--mass] [--] FILE\n")
string(APPEND usage "       cad render [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE\n")
# With `cad render --diff` (T-429, D-064) the render line names the option; tests/CMakeLists.txt passes
# USAGE_RENDER_DIFF once that task's notes exist.
if(USAGE_RENDER_DIFF)
  string(REPLACE "cad render [-o OUT.png]" "cad render [--diff OLD] [-o OUT.png]" usage "${usage}")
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

# png(<name> <file> <size hex>): the file starts with the PNG signature and an IHDR of size x size,
# 8-bit RGB.
function(png name path size_hex)
  if(NOT EXISTS "${path}")
    list(APPEND failures "${name}: ${path} is missing")
  else()
    file(READ "${path}" head LIMIT 29 HEX)
    set(want "89504e470d0a1a0a0000000d49484452${size_hex}${size_hex}0802000000")
    if(NOT head STREQUAL "${want}")
      list(APPEND failures "${name}: head ${head}, want ${want}")
    endif()
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

# --- the default output --------------------------------------------------------------------------
run(default 0 "bracket: wrote bracket.png\n" "" ARGS render bracket.part)
png(default "${WORK}/bracket.png" "00000320")
if(EXISTS "${WORK}/bracket.png")
  file(SHA256 "${WORK}/bracket.png" first)
  run(again 0 "bracket: wrote bracket.png\n" "" ARGS render bracket.part)
  file(SHA256 "${WORK}/bracket.png" second)
  if(NOT first STREQUAL second)
    list(APPEND failures "again: the bytes changed between two runs")
  endif()
endif()

# --- options -------------------------------------------------------------------------------------
run(small 0 "bracket: wrote iso64.png\n" "" ARGS render -o iso64.png --size 64 bracket.part)
png(small "${WORK}/iso64.png" "00000040")
run(small_ddash 0 "bracket: wrote iso64b.PNG\n" "" ARGS render --size 64 -o iso64b.PNG -- bracket.part)
run(top 0 "bracket: wrote top64.png\n" "" ARGS render --view top --size 64 -o top64.png bracket.part)
png(top "${WORK}/top64.png" "00000040")
if(EXISTS "${WORK}/iso64.png" AND EXISTS "${WORK}/iso64b.PNG" AND EXISTS "${WORK}/top64.png")
  file(SHA256 "${WORK}/iso64.png" a)
  file(SHA256 "${WORK}/iso64b.PNG" b)
  file(SHA256 "${WORK}/top64.png" t)
  if(NOT a STREQUAL b)
    list(APPEND failures "small_ddash: the same options gave other bytes")
  endif()
  if(a STREQUAL t)
    list(APPEND failures "top: the top view is the same image as the iso view")
  endif()
endif()
run(front 0 "bracket: wrote f.png\n" "" ARGS render --view front --size 32 -o f.png bracket.part)
run(right 0 "bracket: wrote r.png\n" "" ARGS render --view right --size 32 -o r.png bracket.part)

# --- status 1 ------------------------------------------------------------------------------------
run(cannot_read 1 "" "cad render: cannot read 'missing.part'\n" ARGS render missing.part)
run(does_not_parse 1 "" "bad.part:2:1: error: expected '}'\n" ARGS render bad.part)
run(does_not_build 1 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS render deep.part)
if(EXISTS "${WORK}/deep.png")
  list(APPEND failures "does_not_build: deep.png was written")
endif()
run(cannot_write 1 "" "cad render: cannot write 'no/such/dir/x.png'\n" ARGS render -o no/such/dir/x.png --size 16 bracket.part)

# --- status 2 ------------------------------------------------------------------------------------
run(no_file 2 "" "cad render: no input file\n${usage}" ARGS render)
run(two_files 2 "" "cad render: more than one input file\n${usage}" ARGS render a.part b.part)
run(bad_view 2 "" "cad render: unknown view 'side': use iso, top, front or right\n${usage}" ARGS render --view side bracket.part)
run(bad_size 2 "" "cad render: bad size '9': use a whole number from 16 to 4096\n${usage}" ARGS render --size 9 bracket.part)
run(not_png 2 "" "cad render: cad render writes PNG: 'x.stl' does not end in .png\n${usage}" ARGS render -o x.stl bracket.part)
run(unknown 2 "" "cad render: unknown option '--face'\n${usage}" ARGS render --face x bracket.part)
run(no_o 2 "" "cad render: option '-o' needs a file name\n${usage}" ARGS render bracket.part -o)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad render:\n  ${text}")
endif()
