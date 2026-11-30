# check_cad_check_asm.cmake — acceptance test for T-343 (ctest cli_cad_check_asm).
#
# Runs `cad check` on assembly files in a fresh scratch directory and checks exit statuses, stdout and
# stderr exactly (SPEC §6.2, D-039):
# - an assembly whose mates hold: status 0 and the count line; --all prints every mate;
# - a mate that fails: status 1 and its line;
# - the part files are found from the assembly's folder, whatever the working directory is;
# - status 2 for what stops the check: an assembly or a part that cannot be read, an assembly or a part
#   that does not parse, a bad mate statement;
# - --rules with an assembly: a usage error (status 2, the message and the usage), before any file is read;
# - a part file is still checked as a part.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>] -P check_cad_check_asm.cmake

if(NOT EXE OR NOT WORK)
  message(FATAL_ERROR "EXE and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}/sub/parts")
# A block 100 x 60 x 20 with a hole of diameter 6, 10 deep, down from the top at (50, 30).
set(box "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n")
string(APPEND box "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n")
string(APPEND box "    diameter 6\n    depth 10\n")
string(APPEND box "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n")
# A pin of radius 3 about Z through the origin, 30 long.
set(pin "part \"pin\" {\n  units mm\n  op revolve \"pin\" {\n    axis Z\n")
string(APPEND pin "    profile polygon((0, 0), (3, 0), (3, 30), (0, 30))\n  }\n}\n")
set(plate "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n")
file(WRITE "${WORK}/sub/box.part" "${box}")
file(WRITE "${WORK}/sub/parts/pin.part" "${pin}")
file(WRITE "${WORK}/sub/plate.part" "${plate}")
file(WRITE "${WORK}/sub/broken.part" "part \"b\" {\n")

set(head "assembly \"e\" {\n")                                            # 1
string(APPEND head "  use part box from \"box.part\"\n")                  # 2
string(APPEND head "  use part plate from \"plate.part\"\n")              # 3
string(APPEND head "  use part pin from \"parts/pin.part\"\n")            # 4
string(APPEND head "  instance box \"base\" at(0, 0, 0)\n")               # 5
set(m8 "  mate coincident(base.stock.top, lid.stock.bottom)\n")           # 8
set(m9 "  mate concentric(base.m.bore, dowel.pin.side[1])\n")             # 9
file(WRITE "${WORK}/sub/good.asm"
     "${head}  instance plate \"lid\" at(10, 10, 20)\n  instance pin \"dowel\" at(50, 30, 0)\n${m8}${m9}}\n")
file(WRITE "${WORK}/sub/off.asm"
     "${head}  instance plate \"lid\" at(10, 10, 20)\n  instance pin \"dowel\" at(50.3, 30, 0)\n${m8}${m9}}\n")
file(WRITE "${WORK}/sub/-x.asm" "assembly \"a\" {\n}\n")
file(WRITE "${WORK}/sub/nopart.asm" "assembly \"a\" {\n  use part gone from \"gone.part\"\n}\n")
file(WRITE "${WORK}/sub/badpart.asm" "assembly \"a\" {\n  use part b from \"broken.part\"\n}\n")
file(WRITE "${WORK}/sub/badmate.asm"
     "${head}  instance plate \"lid\" at(10, 10, 20)\n  mate coincident(base.stock.top, base.stock.bottom)\n}\n")
file(WRITE "${WORK}/sub/syntax.asm" "assembly \"a\" {\n")
# A part file whose name does not end in .asm is checked as a part, even when it describes an assembly.
file(WRITE "${WORK}/sub/asm.part" "assembly \"a\" {\n}\n")

set(failures "")
set(usage "usage: cad fmt [--check] [--] [FILE...]\n       cad build [--names] [-o OUT.stl] [--] FILE\n")
string(APPEND usage "       cad diff [--faces | --checks | --geometry] [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--face NAME] [--] FILE\n")
string(APPEND usage "       cad names [--] FILE\n")
string(APPEND usage "       cad explain [--] FILE NAME\n")
string(APPEND usage "       cad mv [--] FILE OLD NEW\n")
string(APPEND usage "       cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS\n")
string(APPEND usage "       cad bom [--] FILE\n")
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

set(count "2 mates checked, 0 failed\n")
run(good sub 0 "${count}" "" ARGS check good.asm)
run(good_ddash sub 0 "${count}" "" ARGS check -- good.asm)
set(lines "ok   good.asm:8:3: coincident(base.stock.top, lid.stock.bottom)\n")
string(APPEND lines "ok   good.asm:9:3: concentric(base.m.bore, dowel.pin.side[1])\n")
run(good_all sub 0 "${lines}${count}" "" ARGS check --all good.asm)
run(no_mates sub 0 "0 mates checked, 0 failed\n" "" ARGS check -- -x.asm)

# From the folder above: the parts are found beside the assembly, not in the working directory.
set(lines "ok   sub/good.asm:8:3: coincident(base.stock.top, lid.stock.bottom)\n")
string(APPEND lines "ok   sub/good.asm:9:3: concentric(base.m.bore, dowel.pin.side[1])\n")
run(from_above . 0 "${lines}${count}" "" ARGS check --all sub/good.asm)

set(fail "FAIL off.asm:9:3: concentric(base.m.bore, dowel.pin.side[1]): 0.3 mm apart\n")
run(off sub 1 "${fail}2 mates checked, 1 failed\n" "" ARGS check off.asm)
run(off_all sub 1
    "ok   off.asm:8:3: coincident(base.stock.top, lid.stock.bottom)\n${fail}2 mates checked, 1 failed\n" ""
    ARGS check --all off.asm)

run(cannot_read sub 2 "" "cad check: cannot read 'missing.asm'\n" ARGS check missing.asm)
run(does_not_parse sub 2 "" "syntax.asm:2:1: error: expected '}'\n" ARGS check syntax.asm)
run(part_missing sub 2 "" "nopart.asm:2:3: error: use: cannot read 'gone.part'\n" ARGS check nopart.asm)
run(part_missing_above . 2 "" "sub/nopart.asm:2:3: error: use: cannot read 'sub/gone.part'\n" ARGS check sub/nopart.asm)
run(part_broken sub 2 "" "broken.part:2:1: error: expected '}'\n" ARGS check badpart.asm)
run(bad_mate sub 2 "" "badmate.asm:7:8: error: mate: same_instance\n" ARGS check badmate.asm)

# --rules does not apply to an assembly: said before any file is read (neither file exists).
run(rules sub 2 "" "cad check: --rules does not apply to an assembly\n${usage}"
    ARGS check --rules none.rules missing.asm)

# Not named .asm: checked as a part, as before.
run(plate sub 0 "0 checks, 0 failed\n" "" ARGS check plate.part)
run(asm_in_part sub 2 "" "asm.part:1:1: error: not a part: cad check checks `part` files\n" ARGS check asm.part)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad check (assembly):\n  ${text}")
endif()
