# check_cad_render_diff.cmake — acceptance test for T-429 (ctest cli_cad_render_diff).
#
# Runs `cad render --diff OLD FILE` in a fresh scratch directory and checks exit statuses, stdout,
# stderr and the written file (D-064):
# - a PNG beside FILE by default, the line naming FILE's part; -o, --view and --size as for a part;
# - the same files give the same bytes; a diff is another image than FILE alone; a part against itself
#   is FILE alone;
# - status 1: OLD cannot be read or does not parse (its line names OLD); nothing is written then;
# - status 2: --diff with an assembly, with the usage.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<bracket.part> [-DLAUNCHER=<cmd|arg|...>]
#              -P check_cad_render_diff.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE)
  message(FATAL_ERROR "EXE, WORK and EXAMPLE must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")
file(READ "${EXAMPLE}" old)
file(WRITE "${WORK}/old.part" "${old}")
# The new version: the cable slot 12 deep instead of 8.
string(REPLACE "    depth 8\n" "    depth 12\n" new "${old}")
if(new STREQUAL old)
  message(FATAL_ERROR "the example has no `depth 8` line to change")
endif()
file(WRITE "${WORK}/new.part" "${new}")
file(WRITE "${WORK}/broken.part" "part \"b\" {\n")

set(failures "")

# run(<name> <expected status> <expected stdout> <expected stderr or "PREFIX:<text>"> ARGS <args...>)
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
  if(want_err MATCHES "^PREFIX:")
    string(SUBSTRING "${want_err}" 7 -1 prefix)
    string(LENGTH "${prefix}" n)
    string(SUBSTRING "${err}" 0 ${n} head)
    if(NOT head STREQUAL prefix)
      list(APPEND failures "${name}: stderr [${err}] does not start with [${prefix}]")
    endif()
  elseif(NOT err STREQUAL "${want_err}")
    list(APPEND failures "${name}: stderr [${err}], want [${want_err}]")
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

function(png name path size_hex)
  if(NOT EXISTS "${path}")
    list(APPEND failures "${name}: ${path} was not written")
  else()
    file(READ "${path}" head LIMIT 29 HEX)
    set(want "89504e470d0a1a0a0000000d49484452${size_hex}${size_hex}0802000000")
    if(NOT head STREQUAL want)
      list(APPEND failures "${name}: ${path} does not start with a PNG signature and IHDR (${head})")
    endif()
  endif()
  set(failures "${failures}" PARENT_SCOPE)
endfunction()

run(default 0 "bracket: wrote new.png\n" "" ARGS render --diff old.part new.part)
png(default "${WORK}/new.png" "00000320")
run(small 0 "bracket: wrote d1.png\n" "" ARGS render -o d1.png --size 64 --view top --diff old.part new.part)
run(again 0 "bracket: wrote d2.png\n" "" ARGS render --diff old.part --view top --size 64 -o d2.png -- new.part)
run(alone 0 "bracket: wrote n.png\n" "" ARGS render -o n.png --size 64 --view top new.part)
run(self 0 "bracket: wrote s.png\n" "" ARGS render --diff new.part -o s.png --size 64 --view top new.part)
png(small "${WORK}/d1.png" "00000040")
if(EXISTS "${WORK}/d1.png" AND EXISTS "${WORK}/d2.png" AND EXISTS "${WORK}/n.png" AND EXISTS "${WORK}/s.png")
  file(SHA256 "${WORK}/d1.png" d1)
  file(SHA256 "${WORK}/d2.png" d2)
  file(SHA256 "${WORK}/n.png" n)
  file(SHA256 "${WORK}/s.png" s)
  if(NOT d1 STREQUAL d2)
    list(APPEND failures "again: the same files gave other bytes")
  endif()
  if(d1 STREQUAL n)
    list(APPEND failures "alone: the diff is the same image as the new part alone")
  endif()
  if(NOT s STREQUAL n)
    list(APPEND failures "self: a part against itself is not the part alone")
  endif()
endif()

run(gone 1 "" "cad render: cannot read 'gone.part'\n" ARGS render -o g.png --diff gone.part new.part)
run(broken 1 "" "broken.part:2:1: error: expected '}'\n" ARGS render -o b.png --diff broken.part new.part)
foreach(f g.png b.png)
  if(EXISTS "${WORK}/${f}")
    list(APPEND failures "${f} was written")
  endif()
endforeach()
run(asm 2 "" "PREFIX:cad render: cad render --diff compares two part files, not assemblies\nusage: " ARGS render --diff a.asm new.part)
execute_process(COMMAND ${launcher} "${EXE}" render --diff a.asm new.part WORKING_DIRECTORY "${WORK}"
                RESULT_VARIABLE rc ERROR_VARIABLE err OUTPUT_QUIET)
string(FIND "${err}" "cad render [--diff OLD] [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE\n" at)
if(at LESS 0)
  list(APPEND failures "usage: the render line does not name --diff (${err})")
endif()

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad render --diff:\n  ${text}")
endif()
