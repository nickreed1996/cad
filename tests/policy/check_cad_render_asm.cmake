# check_cad_render_asm.cmake — acceptance test for T-417 (ctest cli_cad_render_asm).
#
# Runs `cad render` on assembly files in a fresh scratch directory and checks exit statuses, stdout,
# stderr and the written file (D-060):
# - an assembly: one PNG, by default beside the assembly with the extension .png, the line naming the
#   assembly; -o, --view and --size as for a part;
# - the parts are found from the assembly's folder, whatever the working directory is;
# - the same assembly gives the same bytes; another view other bytes;
# - status 1 with the assembly's lines (no instance, a part that cannot be read or parsed); nothing is
#   written then;
# - a part file is still rendered as a part.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>] -P check_cad_render_asm.cmake

if(NOT EXE OR NOT WORK)
  message(FATAL_ERROR "EXE and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}/sub")
file(MAKE_DIRECTORY "${WORK}/out")
set(box "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n")
string(APPEND box "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n")
string(APPEND box "    diameter 6\n    depth 10\n")
string(APPEND box "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n")
file(WRITE "${WORK}/sub/box.part" "${box}")
file(WRITE "${WORK}/sub/plate.part" "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n")
file(WRITE "${WORK}/sub/broken.part" "part \"b\" {\n")
set(head "assembly \"enclosure\" {\n  use part box from \"box.part\"\n  use part plate from \"plate.part\"\n")
file(WRITE "${WORK}/sub/e.asm"
     "${head}  instance box \"base\" at(0, 0, 0)\n  instance plate \"lid\" at(10, 10, 20)\n"
     "  instance box \"upper\" at(100, 60, 45) rotate(Z, 180deg)\n}\n")
file(WRITE "${WORK}/sub/empty.asm" "${head}}\n")
file(WRITE "${WORK}/sub/nopart.asm" "assembly \"a\" {\n  use part g from \"gone.part\"\n  instance g \"i\" at(0, 0, 0)\n}\n")
file(WRITE "${WORK}/sub/badpart.asm" "assembly \"a\" {\n  use part b from \"broken.part\"\n  instance b \"i\" at(0, 0, 0)\n}\n")

set(failures "")

# run(<name> <dir under WORK> <expected status> <expected stdout> <expected stderr> ARGS <args...>)
function(run name dir want_rc want_out want_err)
  cmake_parse_arguments(R "" "" "ARGS" ${ARGN})
  execute_process(COMMAND ${launcher} "${EXE}" ${R_ARGS}
                  WORKING_DIRECTORY "${WORK}/${dir}"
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

# The default output: beside the assembly, extension .png, 800 x 800.
run(default sub 0 "enclosure: wrote e.png\n" "" ARGS render e.asm)
png(default "${WORK}/sub/e.png" "00000320")

# From the folder above, -o and options: the parts are still found; the same options give the same
# bytes, another view other bytes.
run(small . 0 "enclosure: wrote out/a.png\n" "" ARGS render -o out/a.png --size 64 sub/e.asm)
run(small_ddash . 0 "enclosure: wrote out/b.png\n" "" ARGS render --size 64 -o out/b.png -- sub/e.asm)
run(top . 0 "enclosure: wrote out/t.png\n" "" ARGS render --view top --size 64 -o out/t.png sub/e.asm)
png(small "${WORK}/out/a.png" "00000040")
png(top "${WORK}/out/t.png" "00000040")
if(EXISTS "${WORK}/out/a.png" AND EXISTS "${WORK}/out/b.png" AND EXISTS "${WORK}/out/t.png")
  file(SHA256 "${WORK}/out/a.png" a)
  file(SHA256 "${WORK}/out/b.png" b)
  file(SHA256 "${WORK}/out/t.png" t)
  if(NOT a STREQUAL b)
    list(APPEND failures "small_ddash: the same options gave other bytes")
  endif()
  if(a STREQUAL t)
    list(APPEND failures "top: the top view gave the iso view's bytes")
  endif()
endif()

# The assembly's own refusals, status 1, nothing written.
run(empty sub 1 "" "empty.asm:1:1: error: nothing to render: the assembly has no instance\n" ARGS render empty.asm)
run(nopart sub 1 "" "nopart.asm:2:3: error: use: cannot read 'gone.part'\n" ARGS render nopart.asm)
run(badpart sub 1 "" "broken.part:2:1: error: expected '}'\n" ARGS render badpart.asm)
foreach(f empty.png nopart.png badpart.png)
  if(EXISTS "${WORK}/sub/${f}")
    list(APPEND failures "${f} was written")
  endif()
endforeach()

# A part file is still a part.
run(part sub 0 "box: wrote box.png\n" "" ARGS render --size 32 box.part)
png(part "${WORK}/sub/box.png" "00000020")

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad render on assemblies:\n  ${text}")
endif()
