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

# `cad diff --asm FILE` (T-353, SPEC §6.4): after the diff, the mates of the named assemblies that the
# change breaks.
if(USAGE_DIFF_ASM)
  file(MAKE_DIRECTORY "${WORK}/ia/parts")
  file(MAKE_DIRECTORY "${WORK}/ia/old")
  set(plain "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n")
  set(holed "${plain}  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n")
  string(APPEND holed "    diameter 6\n    depth 10\n")
  string(APPEND holed "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n")
  string(APPEND plain "}\n")
  file(WRITE "${WORK}/ia/old/box.part" "${holed}")
  file(WRITE "${WORK}/ia/parts/box.part" "${plain}")
  file(WRITE "${WORK}/ia/parts/kept.part" "${holed}")
  set(asm_head "assembly \"e\" {\n  use part box from \"parts/box.part\"\n  use part pin from \"pin.part\"\n")
  string(APPEND asm_head "  instance box \"base\" at(0, 0, 0)\n  instance pin \"dowel\" at(50, 30, 0)\n")
  file(WRITE "${WORK}/ia/e.asm" "${asm_head}  mate concentric(base.m.bore, dowel.pin.side[1])\n}\n")
  file(WRITE "${WORK}/ia/rig.asm"
       "${asm_head}  instance box \"second\" at(200, 0, 0)\n  mate coincident(base.stock.top, dowel.pin.end)\n"
       "  mate concentric(dowel.pin.side[1], second.m.floor)\n}\n")
  file(WRITE "${WORK}/ia/other.asm"
       "assembly \"o\" {\n  use part box from \"elsewhere/box.part\"\n  use part pin from \"pin.part\"\n"
       "  instance box \"base\" at(0, 0, 0)\n  instance pin \"dowel\" at(0, 0, 0)\n"
       "  mate concentric(base.m.bore, dowel.pin.side[1])\n}\n")
  file(WRITE "${WORK}/ia/bad.asm" "assembly \"e\" {\n")
  set(tree "- setup top\n- op hole \"m\"\n")
  set(e_line "breaks mate base↔dowel in ia/e.asm\n")
  set(rig_line "breaks mate dowel↔second in ia/rig.asm\n")
  run(asm_one 1 "${tree}${e_line}" "" ARGS diff --asm ia/e.asm ia/old/box.part ia/parts/box.part)
  run(asm_after_files 1 "${tree}${e_line}" "" ARGS diff ia/old/box.part ia/parts/box.part --asm ia/e.asm)
  # Several assemblies: their lines in the order given; one that does not use the part gives none.
  run(asm_order 1 "${tree}${rig_line}${e_line}" ""
      ARGS diff --asm ia/rig.asm --asm ia/other.asm --asm ia/e.asm ia/old/box.part ia/parts/box.part)
  run(asm_none_uses 1 "${tree}" "" ARGS diff --asm ia/other.asm ia/old/box.part ia/parts/box.part)
  # The part is matched by the NEW file's path: the old side's path does not count.
  run(asm_new_side 1 "+ setup top\n+ op hole \"m\"\n" "" ARGS diff --asm ia/e.asm ia/parts/box.part ia/old/box.part)
  # With a level option the lines follow that level's output.
  run(asm_faces 1 "- m.bore\n- m.floor\n${e_line}" ""
      ARGS diff --faces --asm ia/e.asm ia/old/box.part ia/parts/box.part)
  # No change, nothing broken: status 0 and no output.
  run(asm_same 0 "" "" ARGS diff --asm ia/e.asm ia/parts/kept.part ia/parts/kept.part)
  # What stops it: status 2, one line on stderr, nothing on stdout — the diff's text included.
  run(asm_cannot_read 2 "" "cad diff: cannot read 'ia/nope.asm'\n"
      ARGS diff --asm ia/e.asm --asm ia/nope.asm ia/old/box.part ia/parts/box.part)
  run(asm_does_not_parse 2 "" "ia/bad.asm:2:1: error: expected '}'\n"
      ARGS diff --asm ia/e.asm --asm ia/bad.asm ia/old/box.part ia/parts/box.part)
  run(asm_part_first 2 "" "cad diff: cannot read 'ia/nope.part'\n"
      ARGS diff --asm ia/nope.asm ia/nope.part ia/parts/box.part)
  run(asm_diff_error_first 2 "" "bad.part:2:1: error: expected '}'\n" ARGS diff --asm ia/bad.asm old.part bad.part)
  run(asm_needs_file 2 "" "cad diff: --asm needs a file\n${usage}" ARGS diff ia/old/box.part ia/parts/box.part --asm)
endif()

# The git form takes its assemblies from the environment variable CAD_ASM (T-363, D-047): the lines
# follow the diff, the part is matched by the path git names, and nothing ever makes the exit status
# non-zero.
if(GIT_ASM AND USAGE_DIFF_ASM)
  # run_env(<name> <CAD_ASM value, or UNSET> <expected stdout> ARGS <args...>): status 0, empty stderr.
  function(run_env name value want_out)
    cmake_parse_arguments(R "" "" "ARGS" ${ARGN})
    if(value STREQUAL "UNSET")
      set(env_args --unset=CAD_ASM)
    else()
      set(env_args "CAD_ASM=${value}")
    endif()
    execute_process(COMMAND "${CMAKE_COMMAND}" -E env ${env_args} ${launcher} "${EXE}" ${R_ARGS}
                    WORKING_DIRECTORY "${WORK}"
                    RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
    if(NOT rc STREQUAL "0")
      list(APPEND failures "${name}: status ${rc}, want 0 (stderr: ${err})")
    endif()
    if(NOT out STREQUAL "${want_out}")
      list(APPEND failures "${name}: stdout [${out}], want [${want_out}]")
    endif()
    if(NOT err STREQUAL "")
      list(APPEND failures "${name}: stderr [${err}], want nothing")
    endif()
    set(failures "${failures}" PARENT_SCOPE)
  endfunction()

  set(git_args diff --git ia/parts/box.part ia/old/box.part 1111111 100644 ia/parts/box.part 2222222 100644)
  set(head "cad diff ia/parts/box.part\n${tree}")
  run_env(git_asm_one "ia/e.asm" "${head}${e_line}" ARGS ${git_args})
  run_env(git_asm_two ":ia/rig.asm::ia/other.asm:ia/e.asm:" "${head}${rig_line}${e_line}" ARGS ${git_args})
  run_env(git_asm_unset UNSET "${head}" ARGS ${git_args})
  run_env(git_asm_empty "" "${head}" ARGS ${git_args})
  run_env(git_asm_none_uses "ia/other.asm" "${head}" ARGS ${git_args})
  # The part is the path git names, not the files it hands over: with another path nothing matches.
  run_env(git_asm_path "ia/e.asm" "cad diff elsewhere/box.part\n${tree}"
          ARGS diff --git elsewhere/box.part ia/old/box.part 1111111 100644 ia/parts/box.part 2222222 100644)
  file(WRITE "${WORK}/ia/tmp_new.part" "${plain}")
  run_env(git_asm_temp_files "ia/e.asm" "${head}${e_line}"
          ARGS diff --git ia/parts/box.part ia/old/box.part 1111111 100644 ia/tmp_new.part 2222222 100644)
  # No change in meaning: the line git form prints, and no impact.
  run_env(git_asm_same "ia/e.asm" "cad diff ia/parts/kept.part\nno change in meaning\n"
          ARGS diff --git ia/parts/kept.part ia/parts/kept.part 1111111 100644 ia/parts/kept.part 2222222 100644)
  # What cannot be checked is one line after the diff, never an error.
  run_env(git_asm_cannot_read "ia/e.asm:ia/nope.asm" "${head}cannot check mates: cannot read 'ia/nope.asm'\n"
          ARGS ${git_args})
  run_env(git_asm_bad "ia/e.asm:ia/bad.asm" "${head}cannot check mates: ia/bad.asm:2:1: error: expected '}'\n"
          ARGS ${git_args})
  # A new or a deleted file has one side only: the mates are not looked at.
  run_env(git_asm_new "ia/e.asm" "cad diff ia/parts/box.part\nnew file\n"
          ARGS diff --git ia/parts/box.part /dev/null . . ia/parts/box.part 2222222 100644)
  run_env(git_asm_deleted "ia/nope.asm" "cad diff ia/parts/box.part\ndeleted file\n"
          ARGS diff --git ia/parts/box.part ia/old/box.part 1111111 100644 /dev/null . .)
  # The plain form does not read the variable.
  run_env(plain_ignores_env "ia/e.asm" "" ARGS diff ia/parts/kept.part ia/parts/kept.part)
  execute_process(COMMAND "${CMAKE_COMMAND}" -E env "CAD_ASM=ia/e.asm" ${launcher} "${EXE}"
                          diff ia/old/box.part ia/parts/box.part
                  WORKING_DIRECTORY "${WORK}"
                  RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(NOT rc STREQUAL "1" OR NOT out STREQUAL "${tree}" OR NOT err STREQUAL "")
    list(APPEND failures "plain_ignores_env_changes: status ${rc}, stdout [${out}], stderr [${err}]; want 1, the diff alone, nothing")
  endif()
endif()

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "${text}")
endif()
message(STATUS "cli_cad_diff: all checks passed")
