# check_sources.cmake — repository policy checks, run by the policy_sources test.
#
# Usage: cmake -DROOT=<repository root> -P tests/policy/check_sources.cmake
#
# Enforces:
#   1. Zero dependencies (docs/decisions/D-001): system includes <...> must be C++ or C standard
#      library headers; <execution> is banned; CMake files may not use find_package (except
#      Threads), FetchContent or ExternalProject; no vendored-code directories or submodules.
#   2. Layer order (docs/architecture.md): code in src/cad/<module>/ may include only its own module
#      and modules of a strictly lower rank. Project includes are written "cad/<module>/<file>",
#      except the public C header "cad/cad.h" (include/, D-002), which only the api module includes.
#   3. Documentation (docs/decisions/D-006): every source file starts with a // comment, and every
#      header has #pragma once.
# Prints one line per problem and fails if there are any.

cmake_minimum_required(VERSION 3.21)  # script mode: sets modern policies (IN_LIST, etc.)

if(NOT DEFINED ROOT)
  message(FATAL_ERROR "pass -DROOT=<repository root>")
endif()

# Module ranks. Keep in sync with the table in docs/architecture.md.
set(RANK_core 0)
set(RANK_math 1)
set(RANK_lang 1)
set(RANK_geom 2)
set(RANK_sketch 3)
set(RANK_topo 3)
set(RANK_naming 4)
set(RANK_ops 5)
set(RANK_mesh 4)
set(RANK_model 6)
set(RANK_check 7)
set(RANK_diff 7)
set(RANK_io 7)
set(RANK_api 8)
set(RANK_cli 9)

set(STD_HEADERS
  # C++20 standard library
  algorithm any array atomic barrier bit bitset charconv chrono compare complex concepts
  condition_variable coroutine deque exception filesystem format forward_list fstream functional
  future initializer_list iomanip ios iosfwd iostream istream iterator latch limits list locale map
  memory memory_resource mutex new numbers numeric optional ostream queue random ranges ratio regex
  scoped_allocator semaphore set shared_mutex source_location span sstream stack stdexcept
  stop_token streambuf string string_view syncstream system_error thread tuple type_traits typeindex
  typeinfo unordered_map unordered_set utility valarray variant vector version
  # C library, C++ spelling
  cassert cctype cerrno cfenv cfloat cinttypes climits clocale cmath csetjmp csignal cstdarg cstddef
  cstdint cstdio cstdlib cstring ctime cuchar cwchar cwctype
  # C11 standard library (for the C API)
  assert.h complex.h ctype.h errno.h fenv.h float.h inttypes.h iso646.h limits.h locale.h math.h
  setjmp.h signal.h stdalign.h stdarg.h stdatomic.h stdbool.h stddef.h stdint.h stdio.h stdlib.h
  stdnoreturn.h string.h tgmath.h threads.h time.h uchar.h wchar.h wctype.h)

set(errors "")

# --- Source files ------------------------------------------------------------------------------
file(GLOB_RECURSE src_files LIST_DIRECTORIES false
     "${ROOT}/src/*.hpp" "${ROOT}/src/*.cpp" "${ROOT}/src/*.h" "${ROOT}/src/*.c")
file(GLOB_RECURSE other_files LIST_DIRECTORIES false
     "${ROOT}/include/*.h" "${ROOT}/tests/*.hpp" "${ROOT}/tests/*.cpp"
     "${ROOT}/bench/*.hpp" "${ROOT}/bench/*.cpp" "${ROOT}/app/*.hpp" "${ROOT}/app/*.cpp")

foreach(f IN LISTS src_files other_files)
  file(RELATIVE_PATH rel "${ROOT}" "${f}")

  file(READ "${f}" head LIMIT 16)
  string(SUBSTRING "${head}" 0 2 head)
  if(NOT head STREQUAL "//")
    list(APPEND errors "${rel}: must start with a // comment saying what the file is for (D-006)")
  endif()
  if(rel MATCHES "\\.(hpp|h)$")
    file(STRINGS "${f}" once REGEX "^#pragma once")
    if(NOT once)
      list(APPEND errors "${rel}: header needs #pragma once")
    endif()
  endif()

  set(mod "")
  if(rel MATCHES "^src/")
    if(rel MATCHES "^src/cad/([a-z0-9_]+)/")
      set(mod "${CMAKE_MATCH_1}")
      if(NOT DEFINED RANK_${mod})
        list(APPEND errors "${rel}: unknown module '${mod}': add it to docs/architecture.md and this script")
        set(mod "")
      endif()
    else()
      list(APPEND errors "${rel}: library code must be in src/cad/<module>/")
    endif()
  endif()

  file(STRINGS "${f}" includes REGEX "^[ \t]*#[ \t]*include")
  foreach(line IN LISTS includes)
    if(line MATCHES "#[ \t]*include[ \t]*<([^>]+)>")
      set(h "${CMAKE_MATCH_1}")
      if(h STREQUAL "execution")
        list(APPEND errors "${rel}: <execution> is banned: libstdc++ needs Intel TBB for it, use the core job system (D-001, D-004)")
      elseif(NOT h IN_LIST STD_HEADERS)
        list(APPEND errors "${rel}: <${h}> is not a C++/C standard header, no third-party code (D-001)")
      endif()
    elseif(line MATCHES "#[ \t]*include[ \t]*\"([^\"]+)\"")
      set(h "${CMAKE_MATCH_1}")
      if(h MATCHES "^cad/([a-z0-9_]+)/")
        set(dep "${CMAKE_MATCH_1}")
        if(NOT DEFINED RANK_${dep})
          list(APPEND errors "${rel}: includes unknown module '${dep}' (\"${h}\")")
        elseif(mod AND NOT dep STREQUAL mod)
          if(NOT RANK_${dep} LESS RANK_${mod})
            list(APPEND errors "${rel}: module '${mod}' (rank ${RANK_${mod}}) may not include '${dep}' (rank ${RANK_${dep}}), see docs/architecture.md")
          endif()
        endif()
      elseif(h STREQUAL "cad/cad.h" AND mod STREQUAL "api")
        # The public C header (include/cad/cad.h, D-002) is implemented by the api module only.
      elseif(mod)
        list(APPEND errors "${rel}: write project includes as \"cad/<module>/<file>\" (got \"${h}\")")
      endif()
    endif()
  endforeach()
endforeach()

# --- CMake files -------------------------------------------------------------------------------
file(GLOB_RECURSE cmake_files LIST_DIRECTORIES false
     "${ROOT}/cmake/*.cmake" "${ROOT}/src/*CMakeLists.txt" "${ROOT}/tests/*CMakeLists.txt"
     "${ROOT}/tests/*.cmake" "${ROOT}/bench/*CMakeLists.txt" "${ROOT}/bench/*.cmake")
list(APPEND cmake_files "${ROOT}/CMakeLists.txt")
foreach(cm IN LISTS cmake_files)
  file(RELATIVE_PATH rel "${ROOT}" "${cm}")
  if(rel STREQUAL "tests/policy/check_sources.cmake")
    continue()
  endif()
  # Only code, not comments: no # before the keyword on the line.
  file(STRINGS "${cm}" hits REGEX "^[^#]*(find_package|FetchContent|ExternalProject)")
  foreach(hit IN LISTS hits)
    if(NOT hit MATCHES "find_package[ \t]*\\([ \t]*Threads[ \t)]")
      list(APPEND errors "${rel}: external package use is not allowed (D-001): ${hit}")
    endif()
  endforeach()
endforeach()

foreach(d third_party thirdparty vendor external extern deps)
  if(IS_DIRECTORY "${ROOT}/${d}")
    list(APPEND errors "${d}/: vendored third-party code is not allowed (D-001)")
  endif()
endforeach()
if(EXISTS "${ROOT}/.gitmodules")
  list(APPEND errors ".gitmodules: git submodules are not allowed (D-001)")
endif()

# --- Result ------------------------------------------------------------------------------------
list(LENGTH src_files n_src)
list(LENGTH other_files n_other)
if(errors)
  list(JOIN errors "\n  " text)
  message(FATAL_ERROR "policy check failed:\n  ${text}")
endif()
message(STATUS "policy check passed: ${n_src} library files, ${n_other} other files")
