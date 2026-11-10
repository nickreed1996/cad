# check_grammar_examples.cmake — acceptance test for T-048 (ctest docs_grammar_examples).
#
# The M4 exit criterion is "`cad fmt` round-trips every example". This script extracts the fenced
# blocks of docs/lang/grammar.md by their info string and runs the built `cad` on each:
#   ```part         must already be canonical: `cad fmt --check` exits 0 with no output;
#   ```part-source  must parse: `cad fmt` exits 0.
# It also requires at least five ```part blocks and at least one ```part-source block, and that the
# block under "## Example" is a ```part-source block.
#
# Usage: cmake -DEXE=<path to cad> -DDOC=<grammar.md> -DWORK=<scratch dir> [-DLAUNCHER=<cmd|arg|...>]
#        -P check_grammar_examples.cmake

if(NOT EXE OR NOT DOC OR NOT WORK)
  message(FATAL_ERROR "EXE, DOC and WORK must be set")
endif()
string(REPLACE "|" ";" launcher "${LAUNCHER}")
file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")

# Read the document line by line. file(STRINGS) drops empty lines unless told otherwise and treats
# ';' as a list separator, so read the raw text and split on '\n' after protecting ';'. '[' and ']'
# are protected too: CMake does not split a list on ';' inside an unbalanced '[', so prose such as
# "[1e-6, 1e15)" would merge every following line into one element (found in T-048 round 3).
file(READ "${DOC}" raw)
string(REPLACE ";" "<SEMI>" raw "${raw}")
string(REPLACE "[" "<LBR>" raw "${raw}")
string(REPLACE "]" "<RBR>" raw "${raw}")
string(REPLACE "\n" ";" lines "${raw}")

set(failures "")
set(kind "")          # part, part-source, other, or "" outside a block
set(body "")
set(n_part 0)
set(n_source 0)
set(index 0)
set(after_example 0)  # 1 after the "## Example" heading until the first fence
set(example_kind "")

foreach(line IN LISTS lines)
  if(kind STREQUAL "")
    if(line MATCHES "^## Example[ ]*$")
      set(after_example 1)
    elseif(line MATCHES "^```(.*)$")
      set(info "${CMAKE_MATCH_1}")
      if(info STREQUAL "part")
        set(kind part)
      elseif(info STREQUAL "part-source")
        set(kind part-source)
      else()
        set(kind other)
      endif()
      if(after_example)
        set(example_kind "${info}")
        set(after_example 0)
      endif()
      set(body "")
    endif()
  else()
    if(line STREQUAL "```")
      if(NOT kind STREQUAL "other")
        math(EXPR index "${index} + 1")
        string(REPLACE "<SEMI>" ";" text "${body}")
        string(REPLACE "<LBR>" "[" text "${text}")
        string(REPLACE "<RBR>" "]" text "${text}")
        set(file "${WORK}/block${index}.txt")
        file(WRITE "${file}" "${text}")
        if(kind STREQUAL "part")
          math(EXPR n_part "${n_part} + 1")
          execute_process(COMMAND ${launcher} "${EXE}" fmt --check INPUT_FILE "${file}"
                          RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
          if(NOT rc EQUAL 0)
            execute_process(COMMAND ${launcher} "${EXE}" fmt INPUT_FILE "${file}"
                            OUTPUT_VARIABLE canon ERROR_VARIABLE err2)
            list(APPEND failures
                 "```part block ${index} is not canonical (status ${rc}) ${err}\n--- block:\n${text}--- cad fmt gives:\n${canon}${err2}")
          endif()
        else()
          math(EXPR n_source "${n_source} + 1")
          execute_process(COMMAND ${launcher} "${EXE}" fmt INPUT_FILE "${file}"
                          RESULT_VARIABLE rc OUTPUT_QUIET ERROR_VARIABLE err)
          if(NOT rc EQUAL 0)
            list(APPEND failures "```part-source block ${index} does not parse: ${err}--- block:\n${text}")
          endif()
        endif()
      endif()
      set(kind "")
    else()
      string(APPEND body "${line}\n")
    endif()
  endif()
endforeach()

if(NOT kind STREQUAL "")
  list(APPEND failures "a fenced block is not closed")
endif()
if(n_part LESS 5)
  list(APPEND failures "only ${n_part} ```part blocks, want at least 5")
endif()
if(n_source LESS 1)
  list(APPEND failures "no ```part-source block")
endif()
if(NOT example_kind STREQUAL "part-source")
  list(APPEND failures "the block under '## Example' is fenced ```${example_kind}, want ```part-source")
endif()

if(failures)
  list(JOIN failures "\n" text)
  message(FATAL_ERROR "docs_grammar_examples failed:\n${text}")
endif()
message(STATUS "${n_part} canonical blocks, ${n_source} source blocks: all pass")
