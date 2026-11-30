# check_cad_export.cmake — acceptance test for T-174 (ctest cli_cad_export).
#
# Runs `cad export` on examples/bracket.part (SPEC §0, verbatim) in a fresh scratch directory and
# checks exit statuses, stdout, stderr and the files written:
# - the default output (bracket.step next to the part): the STEP header with the library version,
#   23 ADVANCED_FACEs carrying the 23 generated names, the trailer; the same bytes on a second run
#   and through -o x.stp;
# - -o .stl: header "cad export", the size 84 + 50 * triangles, the same triangles as `cad build -o`;
#   -o .3mf: a zip ("PK\3\4"); -o .obj: "o bracket" then vertices;
# - status 1: a part that cannot be read, does not parse, does not build (no file written), an output
#   that cannot be written (nothing on stdout);
# - status 2: usage errors (the message and the usage), an output whose format is unknown.
# - with USAGE_DXF (T-194): --face NAME to a .dxf file (the default output FILE.dxf), its refusals.
#
# Usage: cmake -DEXE=<path to cad> -DWORK=<scratch dir> -DEXAMPLE=<examples/bracket.part>
#              -DVERSION=<project version> [-DLAUNCHER=<cmd|arg|...>] [-DUSAGE_LEVELS=ON] [-DUSAGE_NAMES=ON] [-DUSAGE_EXPLAIN=ON] [-DUSAGE_MV=ON] [-DUSAGE_DXF=ON] -P check_cad_export.cmake

if(NOT EXE OR NOT WORK OR NOT EXAMPLE OR NOT VERSION)
  message(FATAL_ERROR "EXE, WORK, EXAMPLE and VERSION must be set")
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
string(APPEND usage "       cad diff [--] OLD NEW\n")
string(APPEND usage "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE\n")
string(APPEND usage "       cad check [--all] [--rules FILE] [--] FILE\n")
string(APPEND usage "       cad export [-o OUT] [--] FILE\n")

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

set(names stock.bottom "stock.side[-Y]" "stock.side[+X]" "stock.side[+Y]" "stock.side[-X]"
    top_face.floor cable_slot.floor "cable_slot.wall[-Y]" "cable_slot.corner[+X-Y]"
    "cable_slot.wall[+X]" "cable_slot.corner[+X+Y]" "cable_slot.wall[+Y]" "cable_slot.corner[-X+Y]"
    "cable_slot.wall[-X]" "cable_slot.corner[-X-Y]" "mount[1].bore" "mount[1].floor" "mount[2].bore"
    "mount[2].floor" "mount[3].bore" "mount[3].floor" "mount[4].bore" "mount[4].floor")

# --- STEP, the default output ------------------------------------------------------------------
run(step_default 0 "bracket: wrote bracket.step\n" "" ARGS export bracket.part)
if(NOT EXISTS "${WORK}/bracket.step")
  list(APPEND failures "step_default: bracket.step is missing")
else()
  file(READ "${WORK}/bracket.step" step)
  set(head "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('cad part'),'2;1');\n")
  string(APPEND head "FILE_NAME('bracket','1970-01-01T00:00:00',(''),(''),'cad ${VERSION}','cad','');\n")
  string(APPEND head "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));\n")
  string(APPEND head "ENDSEC;\nDATA;\n#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n")
  string(LENGTH "${head}" head_len)
  string(SUBSTRING "${step}" 0 ${head_len} got_head)
  if(NOT got_head STREQUAL "${head}")
    list(APPEND failures "step_default: header [${got_head}]")
  endif()
  set(tail "ENDSEC;\nEND-ISO-10303-21;\n")
  string(LENGTH "${step}" step_len)
  string(LENGTH "${tail}" tail_len)
  math(EXPR tail_at "${step_len} - ${tail_len}")
  string(SUBSTRING "${step}" ${tail_at} ${tail_len} got_tail)
  if(NOT got_tail STREQUAL "${tail}")
    list(APPEND failures "step_default: trailer [${got_tail}]")
  endif()
  string(REGEX MATCHALL "=ADVANCED_FACE\\(" faces "${step}")
  list(LENGTH faces nfaces)
  if(NOT nfaces EQUAL 23)
    list(APPEND failures "step_default: ${nfaces} ADVANCED_FACEs, want 23")
  endif()
  foreach(n IN LISTS names)
    string(FIND "${step}" "=ADVANCED_FACE('${n}',(" at)
    if(at LESS 0)
      list(APPEND failures "step_default: no ADVANCED_FACE named ${n}")
    endif()
  endforeach()
  string(FIND "${step}" "=MANIFOLD_SOLID_BREP('bracket',#" at)
  if(at LESS 0)
    list(APPEND failures "step_default: no MANIFOLD_SOLID_BREP('bracket', ...)")
  endif()
  string(FIND "${step}" "\r" at)
  if(NOT at LESS 0)
    list(APPEND failures "step_default: a carriage return in the file")
  endif()
  file(READ "${WORK}/bracket.step" first HEX)
  run(step_again 0 "bracket: wrote bracket.step\n" "" ARGS export bracket.part)
  file(READ "${WORK}/bracket.step" second HEX)
  if(NOT first STREQUAL second)
    list(APPEND failures "step_again: the STEP file changed")
  endif()
  run(step_stp 0 "bracket: wrote x.stp\n" "" ARGS export -o x.stp -- bracket.part)
  file(READ "${WORK}/x.stp" third HEX)
  if(NOT first STREQUAL third)
    list(APPEND failures "step_stp: x.stp differs from bracket.step")
  endif()
endif()

# --- the mesh formats --------------------------------------------------------------------------
run(stl 0 "bracket: wrote out.stl\n" "" ARGS export bracket.part -o out.stl)
if(NOT EXISTS "${WORK}/out.stl")
  list(APPEND failures "stl: out.stl is missing")
else()
  file(READ "${WORK}/out.stl" head LIMIT 10 HEX)  # "cad export"
  file(READ "${WORK}/out.stl" count_hex OFFSET 80 LIMIT 4 HEX)
  string(SUBSTRING "${count_hex}" 0 2 b0)
  string(SUBSTRING "${count_hex}" 2 2 b1)
  string(SUBSTRING "${count_hex}" 4 2 b2)
  math(EXPR tris "0x${b0} + 256 * 0x${b1} + 65536 * 0x${b2}")
  math(EXPR want_size "84 + 50 * ${tris}")
  file(SIZE "${WORK}/out.stl" size)
  if(NOT head STREQUAL "636164206578706f7274" OR NOT size EQUAL want_size OR tris LESS 100)
    list(APPEND failures "stl: header [${head}], ${tris} triangles, size ${size}")
  endif()
  execute_process(COMMAND ${launcher} "${EXE}" build bracket.part -o built.stl WORKING_DIRECTORY "${WORK}"
                  RESULT_VARIABLE rc OUTPUT_QUIET ERROR_QUIET)
  file(READ "${WORK}/out.stl" exported OFFSET 80 HEX)
  file(READ "${WORK}/built.stl" built OFFSET 80 HEX)
  if(NOT rc EQUAL 0 OR NOT exported STREQUAL built)
    list(APPEND failures "stl: the triangles differ from cad build -o")
  endif()
endif()
run(threemf 0 "bracket: wrote out.3MF\n" "" ARGS export -o out.3MF bracket.part)
if(NOT EXISTS "${WORK}/out.3MF")
  list(APPEND failures "threemf: out.3MF is missing")
else()
  file(READ "${WORK}/out.3MF" magic LIMIT 4 HEX)
  if(NOT magic STREQUAL "504b0304")
    list(APPEND failures "threemf: magic ${magic}")
  endif()
endif()
run(obj 0 "bracket: wrote out.obj\n" "" ARGS export bracket.part -o out.obj)
if(NOT EXISTS "${WORK}/out.obj")
  list(APPEND failures "obj: out.obj is missing")
else()
  file(READ "${WORK}/out.obj" obj LIMIT 12)
  if(NOT obj MATCHES "^o bracket\nv ")
    list(APPEND failures "obj: starts [${obj}]")
  endif()
endif()

# --- DXF: the profile of one named face (T-194) -------------------------------------------------
if(USAGE_DXF)
  run(dxf 0 "bracket: wrote slot.dxf\n" "" ARGS export -o slot.dxf --face cable_slot.floor bracket.part)
  if(NOT EXISTS "${WORK}/slot.dxf")
    list(APPEND failures "dxf: slot.dxf is missing")
  else()
    file(READ "${WORK}/slot.dxf" dxf)
    set(dxf_head "999\ncad export: face cable_slot.floor of bracket, z = 11\n  0\nSECTION\n  2\nHEADER\n")
    string(LENGTH "${dxf_head}" dxf_head_len)
    string(SUBSTRING "${dxf}" 0 ${dxf_head_len} got)
    string(REGEX MATCHALL "\nARC\n" arcs "${dxf}")
    string(REGEX MATCHALL "\nLINE\n" lines "${dxf}")
    list(LENGTH arcs narcs)
    list(LENGTH lines nlines)
    if(NOT got STREQUAL "${dxf_head}" OR NOT narcs EQUAL 4 OR NOT nlines EQUAL 4 OR NOT dxf MATCHES "  0\nEOF\n$")
      list(APPEND failures "dxf: header [${got}], ${narcs} arcs, ${nlines} lines")
    endif()
    string(FIND "${dxf}" "  0\nARC\n  8\n0\n 10\n67\n 20\n33\n 30\n0\n 40\n3\n 50\n0\n 51\n90\n" at)
    if(at LESS 0)
      list(APPEND failures "dxf: no arc at (67, 33) from 0 to 90 degrees")
    endif()
  endif()
  run(dxf_default 0 "bracket: wrote bracket.dxf\n" "" ARGS export --face "mount[2].floor" bracket.part)
  if(NOT EXISTS "${WORK}/bracket.dxf")
    list(APPEND failures "dxf_default: bracket.dxf is missing")
  else()
    file(READ "${WORK}/bracket.dxf" dxf)
    string(FIND "${dxf}" "999\ncad export: face mount[2].floor of bracket, z = 9\n" at_head)
    string(FIND "${dxf}" "  0\nCIRCLE\n  8\n0\n 10\n90\n 20\n10\n 30\n0\n 40\n2.1\n" at_circle)
    if(NOT at_head EQUAL 0 OR at_circle LESS 0)
      list(APPEND failures "dxf_default: [${dxf}]")
    endif()
  endif()
  run(dxf_no_face 1 "" "bracket.part: error: no face named 'nope'\n" ARGS export -o nope.dxf --face nope bracket.part)
  run(dxf_cylinder 1 "" "bracket.part: error: face mount[1].bore is not a plane perpendicular to X, Y or Z\n"
      ARGS export -o bore.dxf --face "mount[1].bore" bracket.part)
  if(EXISTS "${WORK}/nope.dxf" OR EXISTS "${WORK}/bore.dxf")
    list(APPEND failures "dxf refusals: a file was written")
  endif()
  run(dxf_needs_face 2 "" "cad export: a DXF export needs --face NAME\n${usage}" ARGS export -o a.dxf bracket.part)
  run(face_not_dxf 2 "" "cad export: --face is only for .dxf\n${usage}"
      ARGS export --face cable_slot.floor -o a.stl bracket.part)
  run(face_no_name 2 "" "cad export: option '--face' needs a face name\n${usage}" ARGS export bracket.part --face)
endif()

# --- status 1 ----------------------------------------------------------------------------------
run(cannot_read 1 "" "cad export: cannot read 'missing.part'\n" ARGS export missing.part)
run(does_not_parse 1 "" "bad.part:2:1: error: expected '}'\n" ARGS export bad.part)
if(EXISTS "${WORK}/bad.step")
  list(APPEND failures "does_not_parse: bad.step was written")
endif()
run(does_not_build 1 "" "deep.part:5:3: error: op \"f\": op: too_deep\n" ARGS export deep.part -o deep.stl)
if(EXISTS "${WORK}/deep.stl")
  list(APPEND failures "does_not_build: deep.stl was written")
endif()
run(cannot_write 1 "" "cad export: cannot write 'no/such/dir/x.step'\n"
    ARGS export bracket.part -o no/such/dir/x.step)

# --- status 2 ----------------------------------------------------------------------------------
run(no_file 2 "" "cad export: no input file\n${usage}" ARGS export)
run(two_files 2 "" "cad export: more than one input file\n${usage}" ARGS export a.part b.part)
run(o_last 2 "" "cad export: option '-o' needs a file name\n${usage}" ARGS export bracket.part -o)
run(unknown 2 "" "cad export: unknown option '--names'\n${usage}" ARGS export --names bracket.part)
set(formats ".step, .stp, .stl, .3mf or .obj")
if(USAGE_DXF)
  set(formats ".step, .stp, .stl, .3mf, .obj or .dxf")
endif()
run(format 2 "" "cad export: cannot tell the format of 'a.dwg': use ${formats}\n${usage}"
    ARGS export -o a.dwg bracket.part)
run(unknown_command 2 "" "cad: unknown command 'exprot'\n${usage}" ARGS exprot bracket.part)

if(failures)
  string(REPLACE ";" "\n  " text "${failures}")
  message(FATAL_ERROR "cad export:\n  ${text}")
endif()
