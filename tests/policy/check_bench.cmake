# check_bench.cmake — acceptance test for T-027 (ctest bench_smoke).
#
# Runs `cad_bench --quick` and checks the output format exactly: the CSV header, then one row per
# benchmark in the fixed order, each with six fields, a sample count of 3 and four non-negative
# numbers in std::to_chars form. Timings themselves are not checked (they vary). Also checks that a
# bad argument prints the usage line and exits with status 2, and that the sink line is printed.
#
# Usage: cmake -DEXE=<path to cad_bench> [-DLAUNCHER=<cmd|arg|...>] -P check_bench.cmake

if(NOT EXE)
  message(FATAL_ERROR "EXE not set")
endif()
# LAUNCHER: optional command prefix, '|'-separated (setarch -R under ThreadSanitizer).
string(REPLACE "|" ";" launcher "${LAUNCHER}")

execute_process(COMMAND ${launcher} "${EXE}" --quick
                RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "cad_bench --quick exited with ${rc}\nstderr:\n${err}")
endif()

set(expected_names
    core/fnv1a64_1mib core/parallel_reduce_1m math/orient2d_random math/orient2d_degenerate
    math/orient3d_random math/solve_linear_8 lang/tokenize_example lang/parse_example)

# The output must end with a newline and contain exactly 1 + 8 lines.
string(LENGTH "${out}" len)
if(len EQUAL 0)
  message(FATAL_ERROR "no output")
endif()
math(EXPR last "${len} - 1")
string(SUBSTRING "${out}" ${last} 1 tail)
if(NOT tail STREQUAL "\n")
  message(FATAL_ERROR "output does not end with a newline:\n${out}")
endif()
string(SUBSTRING "${out}" 0 ${last} body)
if(body MATCHES ";")
  message(FATAL_ERROR "output contains ';' (CMake list separator), cannot check:\n${out}")
endif()
string(REPLACE "\n" ";" lines "${body}")
list(LENGTH lines nlines)
if(NOT nlines EQUAL 9)
  message(FATAL_ERROR "expected 9 lines (header + 8 rows), got ${nlines}:\n${out}")
endif()

list(GET lines 0 header)
if(NOT header STREQUAL "name,samples,min_s,median_s,mean_s,max_s")
  message(FATAL_ERROR "bad header: '${header}'")
endif()

# A non-negative double as std::to_chars writes it: digits, optional fraction, optional exponent.
set(num "[0-9]+(\\.[0-9]+)?(e[-+][0-9]+)?")
foreach(i RANGE 1 8)
  list(GET lines ${i} row)
  math(EXPR k "${i} - 1")
  list(GET expected_names ${k} name)
  if(NOT row MATCHES "^([^,]*),([^,]*),([^,]*),([^,]*),([^,]*),([^,]*)$")
    message(FATAL_ERROR "row ${i} does not have six fields: '${row}'")
  endif()
  set(f1 "${CMAKE_MATCH_1}")
  set(f2 "${CMAKE_MATCH_2}")
  set(fields "${CMAKE_MATCH_3};${CMAKE_MATCH_4};${CMAKE_MATCH_5};${CMAKE_MATCH_6}")
  if(NOT f1 STREQUAL name)
    message(FATAL_ERROR "row ${i}: expected name '${name}', got '${f1}'")
  endif()
  if(NOT f2 STREQUAL "3")
    message(FATAL_ERROR "row ${i}: expected 3 samples with --quick, got '${f2}'")
  endif()
  foreach(f IN LISTS fields)
    if(NOT f MATCHES "^${num}$")
      message(FATAL_ERROR "row ${i}: '${f}' is not a non-negative number: '${row}'")
    endif()
  endforeach()
endforeach()

if(NOT err MATCHES "(^|\n)sink [^\n]+")
  message(FATAL_ERROR "no 'sink <value>' line on stderr:\n${err}")
endif()

execute_process(COMMAND ${launcher} "${EXE}" --bogus
                RESULT_VARIABLE rc2 OUTPUT_VARIABLE out2 ERROR_VARIABLE err2)
if(NOT rc2 EQUAL 2)
  message(FATAL_ERROR "cad_bench --bogus: expected exit status 2, got ${rc2}")
endif()
if(NOT err2 STREQUAL "usage: cad_bench [--quick]\n")
  message(FATAL_ERROR "cad_bench --bogus: expected the usage line on stderr, got '${err2}'")
endif()
if(NOT out2 STREQUAL "")
  message(FATAL_ERROR "cad_bench --bogus: expected no stdout, got '${out2}'")
endif()
execute_process(COMMAND ${launcher} "${EXE}" --quick extra RESULT_VARIABLE rc3 OUTPUT_QUIET ERROR_QUIET)
if(NOT rc3 EQUAL 2)
  message(FATAL_ERROR "cad_bench --quick extra: expected exit status 2, got ${rc3}")
endif()

message(STATUS "bench_smoke: format OK")
