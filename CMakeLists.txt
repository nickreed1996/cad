# Root build file for the CAD suite.
#
# Zero third-party dependencies (docs/decisions/D-001): do not add find_package (other than Threads),
# FetchContent, ExternalProject, submodules or vendored code. The policy_sources test enforces this.
# Configure through CMakePresets.json: debug, release, native, asan, tsan (docs/decisions/D-005).
cmake_minimum_required(VERSION 3.21)
project(cad VERSION 0.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

option(CAD_WERROR "Treat warnings as errors" ON)
option(CAD_NATIVE "Optimize for this machine's CPU (-march=native); results must not change (D-004)" OFF)
set(CAD_SANITIZE "" CACHE STRING "Sanitizers to enable, e.g. address;undefined or thread")

# --- Global code generation --------------------------------------------------------------------
# D-004: floating-point results must be reproducible. No fused multiply-add contraction, no fast-math.
if(MSVC)
  add_compile_options(/fp:precise)
else()
  add_compile_options(-ffp-contract=off -fno-fast-math)
endif()

if(CAD_NATIVE AND NOT MSVC)
  add_compile_options(-march=native)
endif()

if(CAD_SANITIZE)
  list(JOIN CAD_SANITIZE "," cad_sanitizers)
  add_compile_options(-fsanitize=${cad_sanitizers} -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=${cad_sanitizers})
endif()

# --- Warning policy ----------------------------------------------------------------------------
# cad_strict_target(<target>): the warning set every project target is built with (D-005).
function(cad_strict_target target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /permissive- $<$<BOOL:${CAD_WERROR}>:/WX>)
  else()
    target_compile_options(${target} PRIVATE
      -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion
      -Wnull-dereference -Wimplicit-fallthrough -Wformat=2 -Wcast-qual -Wundef
      $<$<COMPILE_LANGUAGE:CXX>:-Wold-style-cast -Wnon-virtual-dtor -Woverloaded-virtual>
      $<$<BOOL:${CAD_WERROR}>:-Werror>)
  endif()
endfunction()

# cad_kernel_warnings(<target>): extra rules for library code only. Kernel code must never compare
# floating-point values with == (pass a tolerance); tests may, to check exact reproducibility.
function(cad_kernel_warnings target)
  if(NOT MSVC)
    target_compile_options(${target} PRIVATE -Wfloat-equal)
  endif()
endfunction()

# --- Kernel library ----------------------------------------------------------------------------
# Every .cpp under src/cad/ is part of the library. New files are picked up on the next build.
file(GLOB_RECURSE CAD_KERNEL_SOURCES CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/src/cad/*.cpp")
file(GLOB_RECURSE CAD_KERNEL_HEADERS CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/src/cad/*.hpp")

# The platform's thread library: the one find_package D-001 allows (std::thread needs it on some
# platforms).
find_package(Threads REQUIRED)

add_library(cad_kernel STATIC ${CAD_KERNEL_SOURCES})
target_include_directories(cad_kernel PUBLIC "${PROJECT_SOURCE_DIR}/src")
# The public C API header (include/cad/cad.h, D-002; docs/algorithms/c_api.md).
target_include_directories(cad_kernel PUBLIC "${PROJECT_SOURCE_DIR}/include")
target_link_libraries(cad_kernel PUBLIC Threads::Threads)
target_compile_definitions(cad_kernel PRIVATE CAD_VERSION_STRING="${PROJECT_VERSION}")
cad_strict_target(cad_kernel)
cad_kernel_warnings(cad_kernel)

# Header self-containment: every header must compile on its own, with the kernel warning set.
# This also checks header-only code that no .cpp includes yet.
set(cad_header_checks "")
foreach(header IN LISTS CAD_KERNEL_HEADERS)
  file(RELATIVE_PATH rel "${PROJECT_SOURCE_DIR}/src" "${header}")
  string(MAKE_C_IDENTIFIER "${rel}" id)
  set(out "${PROJECT_BINARY_DIR}/header_check/${id}.cpp")
  file(CONFIGURE OUTPUT "${out}"
       CONTENT "// Generated: checks that ${rel} compiles on its own.\n#include \"${rel}\"\n")
  list(APPEND cad_header_checks "${out}")
endforeach()
if(cad_header_checks)
  add_library(cad_header_check OBJECT ${cad_header_checks})
  target_include_directories(cad_header_check PRIVATE "${PROJECT_SOURCE_DIR}/src")
  cad_strict_target(cad_header_check)
  cad_kernel_warnings(cad_header_check)
endif()

# --- Tests -------------------------------------------------------------------------------------
# Benchmarks (T-027): one program, bench/cad_bench.cpp, built once that file exists. Record
# baselines from the release preset; ctest bench_smoke only checks the output format.
if(EXISTS "${PROJECT_SOURCE_DIR}/bench/cad_bench.cpp")
  add_executable(cad_bench "${PROJECT_SOURCE_DIR}/bench/cad_bench.cpp")
  target_link_libraries(cad_bench PRIVATE cad_kernel)
  cad_strict_target(cad_bench)
  cad_kernel_warnings(cad_bench)
endif()

# The `cad` program (T-043): one file, app/cad.cpp, built once it exists. Every decision it makes
# lives in src/cad/cli/ (unit-tested); ctest cli_cad_fmt runs the program end to end.
if(EXISTS "${PROJECT_SOURCE_DIR}/app/cad.cpp")
  add_executable(cad "${PROJECT_SOURCE_DIR}/app/cad.cpp")
  target_link_libraries(cad PRIVATE cad_kernel)
  cad_strict_target(cad)
  cad_kernel_warnings(cad)
endif()

enable_testing()
add_subdirectory(tests)
