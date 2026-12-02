# Test registration (docs/decisions/D-005).
#
# Every test file becomes its own executable, linked with the project's own harness
# (tests/harness). Register tests with cad_add_test. Tests are written before the code they test,
# usually by someone other than the implementer, and implementers must not change them.

add_library(cad_test_harness STATIC harness/cad_test_main.cpp)
target_include_directories(cad_test_harness PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/harness")
cad_strict_target(cad_test_harness)

# ThreadSanitizer in gcc 13 / clang 18 fails at startup ("unexpected memory mapping") on Linux
# kernels with wide address-space randomization (6.x defaults). Running each test with
# randomization disabled for that process (setarch -R) avoids it without changing system settings.
set(CAD_TEST_LAUNCHER "")
if("thread" IN_LIST CAD_SANITIZE AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_program(CAD_SETARCH setarch)
  if(CAD_SETARCH)
    set(CAD_TEST_LAUNCHER "${CAD_SETARCH}" "${CMAKE_SYSTEM_PROCESSOR}" -R)
  endif()
endif()

# cad_add_test(<name> SOURCES <files...> [REQUIRES <repository-relative paths...>])
#
# REQUIRES lists library files the test needs. Until they all exist, the test is registered as a
# failing placeholder labelled "pending" that prints what is missing, so main still builds while a
# task is in progress. Run `ctest -LE pending` to skip placeholders.
function(cad_add_test name)
  cmake_parse_arguments(T "" "" "SOURCES;REQUIRES" ${ARGN})
  set(missing "")
  foreach(req IN LISTS T_REQUIRES)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${req}")
      list(APPEND missing "${req}")
    endif()
  endforeach()

  if(missing)
    list(JOIN missing ", " missing_text)
    add_test(NAME ${name}
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING (not a test failure): ${name} needs ${missing_text}. If those files are in your task's Scope, create them, then re-run cmake --preset (this choice is made at configure time). Otherwise ignore it."
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(${name} PROPERTIES LABELS pending)
  else()
    add_executable(test_${name} ${T_SOURCES})
    target_link_libraries(test_${name} PRIVATE cad_kernel cad_test_harness)
    cad_strict_target(test_${name})
    add_test(NAME ${name} COMMAND ${CAD_TEST_LAUNCHER} $<TARGET_FILE:test_${name}>)
  endif()
  set_tests_properties(${name} PROPERTIES TIMEOUT 120)
endfunction()

# --- Policy ------------------------------------------------------------------------------------
add_test(NAME policy_sources
         COMMAND ${CMAKE_COMMAND} "-DROOT=${PROJECT_SOURCE_DIR}"
                 -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_sources.cmake")

# --- C API (T-190) ----------------------------------------------------------------------------
# A C11 program, so the public header is proven to compile as C; its own main, no test harness.
set(cad_api_required include/cad/cad.h src/cad/api/cad.cpp src/cad/model/build_report.hpp
    src/cad/mesh/part_mesh.hpp agent-notes/T-190.md)
set(cad_api_missing "")
foreach(req IN LISTS cad_api_required)
  if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${req}")
    list(APPEND cad_api_missing "${req}")
  endif()
endforeach()
if(cad_api_missing)
  list(JOIN cad_api_missing ", " cad_api_missing_text)
  add_test(NAME api_c
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING (not a test failure): api_c needs ${cad_api_missing_text}. If those files are in your task's Scope, create them, then re-run cmake --preset (this choice is made at configure time). Otherwise ignore it."
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(api_c PROPERTIES LABELS pending)
else()
  add_executable(test_api_c unit/api/cad_c_test.c)
  set_target_properties(test_api_c PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF
                                              LINKER_LANGUAGE CXX)
  target_link_libraries(test_api_c PRIVATE cad_kernel)
  cad_strict_target(test_api_c)
  add_test(NAME api_c COMMAND ${CAD_TEST_LAUNCHER} $<TARGET_FILE:test_api_c>)
endif()
set_tests_properties(api_c PROPERTIES TIMEOUT 120)

# --- Benchmarks (T-027) ------------------------------------------------------------------------
# The program is built by the root CMakeLists.txt when bench/cad_bench.cpp exists.
if(TARGET cad_bench)
  # The launcher (setarch -R under tsan, see above) is passed as one '|'-separated argument.
  string(REPLACE ";" "|" cad_bench_launcher "${CAD_TEST_LAUNCHER}")
  add_test(NAME bench_smoke
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad_bench>"
                   "-DLAUNCHER=${cad_bench_launcher}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_bench.cmake")
else()
  add_test(NAME bench_smoke
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: bench_smoke needs bench/cad_bench.cpp"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(bench_smoke PROPERTIES LABELS pending)
endif()
set_tests_properties(bench_smoke PROPERTIES TIMEOUT 300)

# --- core --------------------------------------------------------------------------------------
cad_add_test(core_version SOURCES unit/core/version_test.cpp)
cad_add_test(core_chunking SOURCES unit/core/chunking_test.cpp
             REQUIRES src/cad/core/chunking.hpp)

cad_add_test(core_parallel SOURCES unit/core/parallel_test.cpp
             REQUIRES src/cad/core/parallel.hpp src/cad/core/thread_pool.hpp src/cad/core/chunking.hpp)
cad_add_test(core_arena SOURCES unit/core/arena_test.cpp
             REQUIRES src/cad/core/arena.hpp)
cad_add_test(core_hash SOURCES unit/core/hash_test.cpp
             REQUIRES src/cad/core/hash.hpp)
cad_add_test(core_crc32 SOURCES unit/core/crc32_test.cpp
             REQUIRES src/cad/core/crc32.hpp agent-notes/T-092.md)
cad_add_test(core_timing SOURCES unit/core/timing_test.cpp
             REQUIRES src/cad/core/timing.hpp)
cad_add_test(core_bench SOURCES unit/core/bench_test.cpp
             REQUIRES src/cad/core/bench.hpp)
# --- math --------------------------------------------------------------------------------------
cad_add_test(math_vec3 SOURCES unit/math/vec3_test.cpp
             REQUIRES src/cad/math/vec3.hpp src/cad/math/point3.hpp)
cad_add_test(math_scalar SOURCES unit/math/scalar_test.cpp
             REQUIRES src/cad/math/scalar.hpp)
cad_add_test(math_vec2 SOURCES unit/math/vec2_test.cpp
             REQUIRES src/cad/math/vec2.hpp src/cad/math/point2.hpp)
cad_add_test(math_mat3 SOURCES unit/math/mat3_test.cpp
             REQUIRES src/cad/math/mat3.hpp src/cad/math/vec3.hpp)
cad_add_test(math_eft SOURCES unit/math/eft_test.cpp
             REQUIRES src/cad/math/eft.hpp)
cad_add_test(math_expansion SOURCES unit/math/expansion_test.cpp
             REQUIRES src/cad/math/expansion.hpp src/cad/math/eft.hpp)
cad_add_test(math_predicates SOURCES unit/math/predicates_test.cpp
             REQUIRES src/cad/math/predicates.hpp src/cad/math/expansion.hpp src/cad/math/point2.hpp)

cad_add_test(core_function_ref SOURCES unit/core/function_ref_test.cpp
             REQUIRES src/cad/core/function_ref.hpp)
cad_add_test(core_thread_pool SOURCES unit/core/thread_pool_test.cpp
             REQUIRES src/cad/core/thread_pool.hpp src/cad/core/thread_pool.cpp src/cad/core/function_ref.hpp)
cad_add_test(math_interval SOURCES unit/math/interval_test.cpp
             REQUIRES src/cad/math/interval.hpp src/cad/math/eft.hpp)
cad_add_test(math_segment2 SOURCES unit/math/segment2_test.cpp
             REQUIRES src/cad/math/segment2.hpp src/cad/math/predicates.hpp)
cad_add_test(math_polygon2 SOURCES unit/math/polygon2_test.cpp
             REQUIRES src/cad/math/polygon2.hpp agent-notes/T-076.md)
cad_add_test(math_point_in_polygon SOURCES unit/math/point_in_polygon_test.cpp
             REQUIRES src/cad/math/point_in_polygon.hpp agent-notes/T-098.md)
cad_add_test(math_polygon_holes SOURCES unit/math/polygon_holes_test.cpp
             REQUIRES src/cad/math/polygon_holes.hpp agent-notes/T-100.md)
cad_add_test(math_split_polygon SOURCES unit/math/split_polygon_test.cpp
             REQUIRES src/cad/math/split_polygon.hpp agent-notes/T-110.md)
cad_add_test(mesh_ear_clip SOURCES unit/mesh/ear_clip_test.cpp
             REQUIRES src/cad/mesh/ear_clip.hpp agent-notes/T-080.md)
cad_add_test(mesh_ear_clip_bridged SOURCES unit/mesh/ear_clip_bridged_test.cpp
             REQUIRES src/cad/mesh/ear_clip.hpp agent-notes/T-087.md)
cad_add_test(mesh_bridge_holes SOURCES unit/mesh/bridge_holes_test.cpp
             REQUIRES src/cad/mesh/bridge_holes.hpp agent-notes/T-089.md)
cad_add_test(mesh_body_mesh SOURCES unit/mesh/body_mesh_test.cpp
             REQUIRES src/cad/mesh/body_mesh.hpp agent-notes/T-081.md)
cad_add_test(mesh_body_mesh_holes SOURCES unit/mesh/body_mesh_holes_test.cpp
             REQUIRES src/cad/mesh/body_mesh.hpp agent-notes/T-091.md)
cad_add_test(mesh_props SOURCES unit/mesh/mesh_props_test.cpp
             REQUIRES src/cad/mesh/mesh_props.hpp agent-notes/T-083.md)
cad_add_test(mesh_point_in_mesh SOURCES unit/mesh/point_in_mesh_test.cpp
             REQUIRES src/cad/mesh/point_in_mesh.hpp agent-notes/T-109.md)
# T-112 changes body_mesh.hpp only: the test waits on the task's notes file.
cad_add_test(mesh_body_mesh_maps SOURCES unit/mesh/body_mesh_maps_test.cpp
             REQUIRES agent-notes/T-112.md src/cad/mesh/body_mesh.hpp)
cad_add_test(mesh_edge_samples SOURCES unit/mesh/edge_samples_test.cpp
             REQUIRES src/cad/mesh/edge_samples.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-137.md)
cad_add_test(mesh_curved_mesh SOURCES unit/mesh/curved_mesh_test.cpp
             REQUIRES src/cad/mesh/curved_mesh.hpp src/cad/mesh/edge_samples.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-138.md)
cad_add_test(io_stl SOURCES unit/io/stl_test.cpp
             REQUIRES src/cad/io/stl.hpp agent-notes/T-084.md)
cad_add_test(io_stl_ascii SOURCES unit/io/stl_ascii_test.cpp
             REQUIRES src/cad/io/stl.hpp agent-notes/T-086.md)
cad_add_test(io_zip SOURCES unit/io/zip_test.cpp
             REQUIRES src/cad/io/zip.hpp agent-notes/T-093.md)
cad_add_test(io_threemf SOURCES unit/io/threemf_test.cpp
             REQUIRES src/cad/io/threemf.hpp agent-notes/T-095.md)
cad_add_test(io_stl_read SOURCES unit/io/stl_read_test.cpp
             REQUIRES src/cad/io/stl_read.hpp agent-notes/T-099.md)
cad_add_test(io_stl_read_ascii SOURCES unit/io/stl_read_ascii_test.cpp
             REQUIRES src/cad/io/stl_read_ascii.hpp agent-notes/T-104.md)
cad_add_test(io_obj SOURCES unit/io/obj_test.cpp
             REQUIRES src/cad/io/obj.hpp agent-notes/T-102.md)
cad_add_test(io_obj_read SOURCES unit/io/obj_read_test.cpp
             REQUIRES src/cad/io/obj_read.hpp agent-notes/T-105.md)
cad_add_test(io_step_text SOURCES unit/io/step_text_test.cpp
             REQUIRES src/cad/io/step_text.hpp agent-notes/T-164.md)
cad_add_test(io_dxf SOURCES unit/io/dxf_test.cpp
             REQUIRES src/cad/io/dxf.hpp agent-notes/T-191.md)
cad_add_test(io_dxf_face SOURCES unit/io/dxf_face_test.cpp
             REQUIRES src/cad/io/dxf_face.hpp src/cad/io/dxf.hpp agent-notes/T-192.md)
cad_add_test(io_step_file SOURCES unit/io/step_file_test.cpp
             REQUIRES src/cad/io/step_file.hpp src/cad/io/step_text.hpp agent-notes/T-165.md)
cad_add_test(io_step_geometry SOURCES unit/io/step_geometry_test.cpp
             REQUIRES src/cad/io/step_geometry.hpp src/cad/io/step_file.hpp src/cad/io/step_text.hpp
                      agent-notes/T-166.md)
cad_add_test(io_step_brep_edges SOURCES unit/io/step_brep_edges_test.cpp
             REQUIRES src/cad/io/step_brep_edges.hpp src/cad/io/step_geometry.hpp
                      src/cad/io/step_file.hpp src/cad/io/step_text.hpp agent-notes/T-167.md)
cad_add_test(io_step_brep SOURCES unit/io/step_brep_test.cpp
             REQUIRES src/cad/io/step_brep.hpp src/cad/io/step_brep_edges.hpp
                      src/cad/io/step_geometry.hpp src/cad/io/step_file.hpp src/cad/io/step_text.hpp
                      src/cad/ops/recess_op.hpp src/cad/ops/stock.hpp agent-notes/T-168.md)
cad_add_test(io_step_part SOURCES unit/io/step_part_test.cpp
             REQUIRES src/cad/io/step_part.hpp src/cad/io/step_brep.hpp src/cad/io/step_brep_edges.hpp
                      src/cad/io/step_geometry.hpp src/cad/io/step_file.hpp src/cad/io/step_text.hpp
                      src/cad/ops/stock.hpp agent-notes/T-169.md)
cad_add_test(math_predicates3d SOURCES unit/math/predicates3d_test.cpp
             REQUIRES src/cad/math/predicates3d.hpp src/cad/math/predicates.hpp src/cad/math/expansion.hpp)
cad_add_test(math_transform SOURCES unit/math/transform_test.cpp
             REQUIRES src/cad/math/transform.hpp)
cad_add_test(math_roots SOURCES unit/math/roots_test.cpp
             REQUIRES src/cad/math/roots.hpp)
cad_add_test(math_dense SOURCES unit/math/dense_test.cpp
             REQUIRES src/cad/math/dense.hpp)

cad_add_test(math_box3 SOURCES unit/math/box3_test.cpp
             REQUIRES src/cad/math/box3.hpp)
cad_add_test(math_poly_roots SOURCES unit/math/poly_roots_test.cpp
             REQUIRES src/cad/math/poly_roots.hpp)

# --- geom --------------------------------------------------------------------------------------
cad_add_test(geom_plane SOURCES unit/geom/plane_test.cpp
             REQUIRES src/cad/geom/plane.hpp)
cad_add_test(geom_line SOURCES unit/geom/line_test.cpp
             REQUIRES src/cad/geom/line.hpp)
cad_add_test(geom_circle SOURCES unit/geom/circle_test.cpp
             REQUIRES src/cad/geom/circle.hpp)
cad_add_test(geom_polygon_ring SOURCES unit/geom/polygon_ring_test.cpp
             REQUIRES src/cad/geom/polygon_ring.hpp src/cad/geom/ring2.hpp src/cad/ops/recess.hpp
                      src/cad/mesh/curved_mesh.hpp agent-notes/T-217.md)
cad_add_test(ops_ring_error_names SOURCES unit/ops/ring_error_names_test.cpp
             REQUIRES src/cad/ops/error_names.hpp src/cad/geom/polygon_ring.hpp agent-notes/T-217.md)
cad_add_test(ops_ring_error_names_outline SOURCES unit/ops/ring_error_names_outline_test.cpp REQUIRES src/cad/geom/outline_ring.hpp agent-notes/T-393.md agent-notes/T-402.md)
cad_add_test(geom_slot_ring SOURCES unit/geom/slot_ring_test.cpp
             REQUIRES src/cad/geom/slot_ring.hpp src/cad/geom/ring2.hpp src/cad/ops/recess.hpp
                      src/cad/mesh/curved_mesh.hpp agent-notes/T-210.md)
cad_add_test(geom_ring2 SOURCES unit/geom/ring2_test.cpp
             REQUIRES src/cad/geom/ring2.hpp agent-notes/T-129.md)
cad_add_test(geom_cylinder SOURCES unit/geom/cylinder_test.cpp
             REQUIRES src/cad/geom/cylinder.hpp)
cad_add_test(geom_line_cylinder SOURCES unit/geom/line_cylinder_test.cpp
             REQUIRES src/cad/geom/line_cylinder.hpp)
cad_add_test(geom_line_cylinder_far SOURCES unit/geom/line_cylinder_far_test.cpp
             REQUIRES src/cad/geom/line_hits.hpp agent-notes/T-038.md)
cad_add_test(geom_sphere SOURCES unit/geom/sphere_test.cpp
             REQUIRES src/cad/geom/sphere.hpp)
cad_add_test(geom_line_sphere SOURCES unit/geom/line_sphere_test.cpp
             REQUIRES src/cad/geom/line_sphere.hpp)
cad_add_test(geom_plane_plane SOURCES unit/geom/plane_plane_test.cpp
             REQUIRES src/cad/geom/plane_plane.hpp)
cad_add_test(geom_plane_sphere SOURCES unit/geom/plane_sphere_test.cpp
             REQUIRES src/cad/geom/plane_sphere.hpp)
cad_add_test(geom_circle_plane SOURCES unit/geom/circle_plane_test.cpp
             REQUIRES src/cad/geom/circle_plane.hpp)
cad_add_test(geom_torus SOURCES unit/geom/torus_test.cpp
             REQUIRES src/cad/geom/torus.hpp)
cad_add_test(geom_ellipse SOURCES unit/geom/ellipse_test.cpp
             REQUIRES src/cad/geom/ellipse.hpp)
cad_add_test(geom_plane_cylinder SOURCES unit/geom/plane_cylinder_test.cpp
             REQUIRES src/cad/geom/plane_cylinder.hpp)
cad_add_test(geom_cone SOURCES unit/geom/cone_test.cpp
             REQUIRES src/cad/geom/cone.hpp)
cad_add_test(geom_line_cone SOURCES unit/geom/line_cone_test.cpp
             REQUIRES src/cad/geom/line_cone.hpp)
cad_add_test(geom_bounds SOURCES unit/geom/bounds_test.cpp
             REQUIRES src/cad/geom/bounds.hpp)
cad_add_test(geom_ellipse_project SOURCES unit/geom/ellipse_project_test.cpp
             REQUIRES src/cad/geom/ellipse_project.hpp)
cad_add_test(geom_line_torus SOURCES unit/geom/line_torus_test.cpp
             REQUIRES src/cad/geom/line_torus.hpp)
cad_add_test(topo_handle SOURCES unit/topo/handle_test.cpp
             REQUIRES src/cad/topo/handle.hpp)
cad_add_test(topo_body SOURCES unit/topo/body_test.cpp
             REQUIRES src/cad/topo/body.hpp)
cad_add_test(topo_validate_handles SOURCES unit/topo/validate_handles_test.cpp
             REQUIRES src/cad/topo/validate.hpp)
# T-060 extends validate.hpp, which already exists; its notes file marks the extension as done.
cad_add_test(topo_validate_rings SOURCES unit/topo/validate_rings_test.cpp
             REQUIRES src/cad/topo/validate.hpp agent-notes/T-060.md)
cad_add_test(topo_validate_partners SOURCES unit/topo/validate_partners_test.cpp
             REQUIRES src/cad/topo/validate.hpp agent-notes/T-061.md)
cad_add_test(topo_validate_owners SOURCES unit/topo/validate_owners_test.cpp
             REQUIRES src/cad/topo/validate.hpp agent-notes/T-063.md)
cad_add_test(topo_validate_connected SOURCES unit/topo/validate_connected_test.cpp
             REQUIRES src/cad/topo/validate.hpp agent-notes/T-066.md)
cad_add_test(topo_validate_euler SOURCES unit/topo/validate_euler_test.cpp
             REQUIRES src/cad/topo/validate.hpp agent-notes/T-068.md)
cad_add_test(topo_geometry SOURCES unit/topo/geometry_test.cpp
             REQUIRES src/cad/topo/geometry.hpp)
cad_add_test(topo_validate_geometry SOURCES unit/topo/validate_geometry_test.cpp
             REQUIRES src/cad/topo/validate_geometry.hpp)
cad_add_test(topo_validate_ends SOURCES unit/topo/validate_ends_test.cpp
             REQUIRES src/cad/topo/validate_geometry.hpp agent-notes/T-072.md)
cad_add_test(topo_validate_on_face SOURCES unit/topo/validate_on_face_test.cpp
             REQUIRES src/cad/topo/validate_geometry.hpp agent-notes/T-074.md)
cad_add_test(topo_volume SOURCES unit/topo/volume_test.cpp
             REQUIRES src/cad/topo/volume.hpp agent-notes/T-077.md)
cad_add_test(topo_euler_mev SOURCES unit/topo/euler_mev_test.cpp
             REQUIRES src/cad/topo/euler.hpp)
cad_add_test(topo_euler_mef SOURCES unit/topo/euler_mef_test.cpp
             REQUIRES src/cad/topo/euler.hpp agent-notes/T-065.md)
cad_add_test(topo_euler_semv SOURCES unit/topo/euler_semv_test.cpp
             REQUIRES src/cad/topo/euler.hpp agent-notes/T-067.md)
cad_add_test(topo_euler_kemr SOURCES unit/topo/euler_kemr_test.cpp
             REQUIRES src/cad/topo/euler.hpp agent-notes/T-069.md)
cad_add_test(topo_euler_kfmrh SOURCES unit/topo/euler_kfmrh_test.cpp
             REQUIRES src/cad/topo/euler.hpp agent-notes/T-070.md)
cad_add_test(topo_euler_kev SOURCES unit/topo/euler_kev_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-079.md)
cad_add_test(topo_euler_kef SOURCES unit/topo/euler_kef_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-082.md)
cad_add_test(topo_euler_jekv SOURCES unit/topo/euler_jekv_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-085.md)
cad_add_test(topo_euler_mfkrh SOURCES unit/topo/euler_mfkrh_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-088.md)
cad_add_test(topo_euler_mekr SOURCES unit/topo/euler_mekr_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-090.md)
cad_add_test(topo_euler_kvfs SOURCES unit/topo/euler_kvfs_test.cpp
             REQUIRES src/cad/topo/euler_inverse.hpp agent-notes/T-094.md)
cad_add_test(topo_build SOURCES unit/topo/build_test.cpp
             REQUIRES src/cad/topo/build.hpp agent-notes/T-108.md)

# --- lang --------------------------------------------------------------------------------------
cad_add_test(lang_ast SOURCES unit/lang/ast_test.cpp
             REQUIRES src/cad/lang/ast.hpp src/cad/lang/ast.cpp)
cad_add_test(lang_expr_parser SOURCES unit/lang/expr_parser_test.cpp
             REQUIRES src/cad/lang/expr_parser.hpp src/cad/lang/expr_parser.cpp src/cad/lang/ast.hpp src/cad/lang/ast.cpp src/cad/lang/lexer.cpp)
cad_add_test(lang_list_expr SOURCES unit/lang/list_expr_test.cpp
             REQUIRES src/cad/lang/expr_parser.cpp src/cad/lang/ast.hpp agent-notes/T-223.md)
cad_add_test(lang_lexer SOURCES unit/lang/lexer_test.cpp
             REQUIRES src/cad/lang/lexer.hpp src/cad/lang/lexer.cpp)
cad_add_test(lang_parser SOURCES unit/lang/parser_test.cpp
             REQUIRES src/cad/lang/parser.hpp src/cad/lang/parser.cpp src/cad/lang/expr_parser.hpp src/cad/lang/expr_parser.cpp src/cad/lang/ast.hpp src/cad/lang/ast.cpp src/cad/lang/lexer.cpp)
# T-029 changes existing files only: the test waits on the task's notes file.
cad_add_test(lang_parser_positions SOURCES unit/lang/parser_positions_test.cpp
             REQUIRES agent-notes/T-029.md src/cad/lang/parser.cpp)
# T-028 changes existing files only, so the test waits on the task's notes file to stay pending.
cad_add_test(lang_expr_limits SOURCES unit/lang/expr_limits_test.cpp
             REQUIRES agent-notes/T-028.md src/cad/lang/expr_format.cpp src/cad/lang/parser.cpp)
cad_add_test(lang_format SOURCES unit/lang/format_test.cpp
             REQUIRES src/cad/lang/format.hpp src/cad/lang/format.cpp src/cad/lang/parser.cpp src/cad/lang/expr_format.cpp)
# T-032 changes format.cpp only: the test waits on the task's notes file.
cad_add_test(lang_format_comments SOURCES unit/lang/format_comments_test.cpp
             REQUIRES agent-notes/T-032.md src/cad/lang/format.cpp)
# Fuzzing of tokenize / parse_file / format_file (M4: "parser fuzzing finds no crashes"). Written
# by the supervisor against existing code; it found no crash, and documents the nesting limits.
cad_add_test(lang_fuzz SOURCES unit/lang/fuzz_test.cpp)
# T-047 changes format.cpp only: the test waits on the task's notes file.
cad_add_test(lang_format_comment_rule_a SOURCES unit/lang/format_comment_rule_a_test.cpp
             REQUIRES agent-notes/T-047.md src/cad/lang/format.cpp)
cad_add_test(lang_expr_format SOURCES unit/lang/expr_format_test.cpp
             REQUIRES src/cad/lang/expr_format.hpp src/cad/lang/expr_format.cpp src/cad/lang/expr_parser.cpp src/cad/lang/ast.cpp src/cad/lang/lexer.cpp)
# T-106 changes existing files only (D-010: statement values): the test waits on the task's notes file.
cad_add_test(lang_statement_value SOURCES unit/lang/statement_value_test.cpp
             REQUIRES agent-notes/T-106.md src/cad/lang/parser.cpp src/cad/lang/format.cpp)

# --- cli ---------------------------------------------------------------------------------------
cad_add_test(cli_fmt SOURCES unit/cli/fmt_test.cpp
             REQUIRES src/cad/cli/fmt.hpp src/cad/cli/fmt.cpp)

# The `cad` program (T-043) is built by the root CMakeLists.txt when app/cad.cpp exists.
if(TARGET cad)
  string(REPLACE ";" "|" cad_cli_launcher "${CAD_TEST_LAUNCHER}")
  # T-147 adds `cad build`: the usage text gains a line once its notes exist.
  set(cad_usage_build OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-147.md")
    set(cad_usage_build ON)
  endif()
  # T-162 adds `cad diff` (after T-147): two more usage lines once its notes exist.
  set(cad_usage_diff OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-162.md")
    set(cad_usage_diff ON)
  endif()
  # T-163 adds `cad check` (after T-161 and T-162): one more usage line once its notes exist.
  set(cad_usage_check OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-163.md")
    set(cad_usage_check ON)
  endif()
  # T-329 adds `cad bom` (after T-328): one more usage line, the last, once its notes exist.
  set(cad_usage_bom OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-329.md")
    set(cad_usage_bom ON)
  endif()
  # T-353 adds --asm FILE to the diff usage line once its notes exist.
  set(cad_usage_diff_asm OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-353.md")
    set(cad_usage_diff_asm ON)
  endif()
  # T-363 makes the git form of `cad diff` read CAD_ASM once its notes exist.
  set(cad_git_asm OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-363.md")
    set(cad_git_asm ON)
  endif()
  # T-349 adds --mass to the bom usage line once its notes exist.
  set(cad_usage_bom_mass OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-349.md")
    set(cad_usage_bom_mass ON)
  endif()
  # T-412 adds `cad render` (after T-408 to T-411): one more usage line once its notes exist.
  set(cad_usage_render OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-412.md")
    set(cad_usage_render ON)
  endif()
  # T-429 adds [--diff OLD] to the render usage line once its notes exist (D-064).
  set(cad_usage_render_diff OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-429.md")
    set(cad_usage_render_diff ON)
  endif()
  # T-205 adds -p PATH to the merge usage line once its notes exist.
  set(cad_usage_merge_path OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-205.md")
    set(cad_usage_merge_path ON)
  endif()
  # T-202 adds `cad merge` (after T-200, T-201): one more usage line once its notes exist.
  set(cad_usage_merge OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-202.md")
    set(cad_usage_merge ON)
  endif()
  # T-188 adds `cad mv` (after T-185, T-186, T-187): one more usage line once its notes exist.
  set(cad_usage_mv OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-188.md")
    set(cad_usage_mv ON)
  endif()
  # T-184 adds `cad explain` and names --geometry in the diff line (after T-182, T-183) once its notes
  # exist.
  set(cad_usage_explain OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-184.md")
    set(cad_usage_explain ON)
  endif()
  # T-180 adds `cad names` (after T-179 and T-178): one more usage line once its notes exist.
  set(cad_usage_names OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-180.md")
    set(cad_usage_names ON)
  endif()
  # T-178 names --faces and --checks in the diff usage line (after T-174, T-177) once its notes exist.
  set(cad_usage_levels OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-178.md")
    set(cad_usage_levels ON)
  endif()
  # T-194 adds --face to the export usage line (DXF export, after T-191..T-193) once its notes exist.
  set(cad_usage_dxf OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-194.md")
    set(cad_usage_dxf ON)
  endif()
  # T-174 adds `cad export` (after T-171): one more usage line once its notes exist.
  set(cad_usage_export OFF)
  if(EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-174.md")
    set(cad_usage_export ON)
  endif()
  add_test(NAME cli_cad_fmt
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_fmt_work"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                   "-DUSAGE_BUILD=${cad_usage_build}"
                   "-DUSAGE_DIFF=${cad_usage_diff}"
                   "-DUSAGE_CHECK=${cad_usage_check}"
                   "-DUSAGE_EXPORT=${cad_usage_export}"
                   "-DUSAGE_LEVELS=${cad_usage_levels}"
                   "-DUSAGE_NAMES=${cad_usage_names}"
                   "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                   "-DUSAGE_MV=${cad_usage_mv}"
                   "-DUSAGE_MERGE=${cad_usage_merge}"
                   "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                   "-DUSAGE_BOM=${cad_usage_bom}"
                   "-DUSAGE_DXF=${cad_usage_dxf}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_fmt.cmake")
  # `cad build` end to end (T-147) on examples/bracket.part, SPEC §0 verbatim.
  if(cad_usage_build)
    add_test(NAME cli_cad_build
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_build_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_DIFF=${cad_usage_diff}"
                     "-DUSAGE_CHECK=${cad_usage_check}"
                     "-DUSAGE_EXPORT=${cad_usage_export}"
                     "-DUSAGE_LEVELS=${cad_usage_levels}"
                     "-DUSAGE_NAMES=${cad_usage_names}"
                     "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_build.cmake")
  else()
    add_test(NAME cli_cad_build
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_build needs agent-notes/T-147.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_build PROPERTIES LABELS pending)
  endif()
  # `cad diff` end to end (T-162): the plain form and the git driver form.
  if(cad_usage_diff)
    add_test(NAME cli_cad_diff
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_diff_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DGIT_ASM=${cad_git_asm}"
                     "-DUSAGE_CHECK=${cad_usage_check}"
                     "-DUSAGE_EXPORT=${cad_usage_export}"
                     "-DUSAGE_LEVELS=${cad_usage_levels}"
                     "-DUSAGE_NAMES=${cad_usage_names}"
                     "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_diff.cmake")
  else()
    add_test(NAME cli_cad_diff
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_diff needs agent-notes/T-162.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_diff PROPERTIES LABELS pending)
  endif()
  # `cad check` end to end (T-163): the bracket, SPEC §5.5's tool, a project rule file.
  if(cad_usage_check)
    add_test(NAME cli_cad_check
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_check_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_EXPORT=${cad_usage_export}"
                     "-DUSAGE_LEVELS=${cad_usage_levels}"
                     "-DUSAGE_NAMES=${cad_usage_names}"
                     "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_check.cmake")
  else()
    add_test(NAME cli_cad_check
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_check needs agent-notes/T-163.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_check PROPERTIES LABELS pending)
  endif()
  # `cad export` end to end (T-174): STEP by default, STL, 3MF and OBJ by extension.
  if(cad_usage_export)
    add_test(NAME cli_cad_export
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_export_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DVERSION=${PROJECT_VERSION}"
                     "-DUSAGE_LEVELS=${cad_usage_levels}"
                     "-DUSAGE_NAMES=${cad_usage_names}"
                     "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_export.cmake")
  else()
    add_test(NAME cli_cad_export
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_export needs agent-notes/T-174.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_export PROPERTIES LABELS pending)
  endif()
  # `cad render` end to end (T-412): a PNG of the bracket, its options and refusals.
  if(cad_usage_render)
    add_test(NAME cli_cad_render
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_render_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                     "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_render.cmake")
  else()
    add_test(NAME cli_cad_render
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_render needs agent-notes/T-412.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_render PROPERTIES LABELS pending)
  endif()
  # `cad bom` end to end (T-329): an assembly's bill of materials.
  if(cad_usage_bom)
    add_test(NAME cli_cad_bom
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_bom_work"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_bom.cmake")
  else()
    add_test(NAME cli_cad_bom
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_bom needs agent-notes/T-329.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_bom PROPERTIES LABELS pending)
  endif()
  # `cad names` end to end (T-180): every name of the bracket with its creating statement.
  if(cad_usage_names)
    add_test(NAME cli_cad_names
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_names_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_EXPLAIN=${cad_usage_explain}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_names.cmake")
  else()
    add_test(NAME cli_cad_names
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_names needs agent-notes/T-180.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_names PROPERTIES LABELS pending)
  endif()
  # `cad explain` and `cad diff --geometry` end to end (T-184).
  if(cad_usage_explain)
    add_test(NAME cli_cad_explain
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_explain_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_MV=${cad_usage_mv}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_explain.cmake")
  else()
    add_test(NAME cli_cad_explain
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_explain needs agent-notes/T-184.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_explain PROPERTIES LABELS pending)
  endif()
  # `cad mv` end to end (T-188): the rename, its record, and the diffs that see it.
  if(cad_usage_mv)
    add_test(NAME cli_cad_mv
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_mv_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     "-DUSAGE_MERGE=${cad_usage_merge}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_mv.cmake")
  else()
    add_test(NAME cli_cad_mv
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_mv needs agent-notes/T-188.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_mv PROPERTIES LABELS pending)
  endif()
  # `cad merge` end to end (T-202): a clean merge, -o, statement and semantic conflicts, usage.
  if(cad_usage_merge)
    add_test(NAME cli_cad_merge
             COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_merge_work"
                     "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                     "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                     "-DUSAGE_DXF=${cad_usage_dxf}"
                     "-DUSAGE_MERGE_PATH=${cad_usage_merge_path}"
                     "-DUSAGE_BOM=${cad_usage_bom}"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_merge.cmake")
  else()
    add_test(NAME cli_cad_merge
             COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_merge needs agent-notes/T-202.md"
                     -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
    set_tests_properties(cli_cad_merge PROPERTIES LABELS pending)
  endif()
else()
  add_test(NAME cli_cad_fmt
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_fmt needs app/cad.cpp"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(cli_cad_fmt PROPERTIES LABELS pending)
endif()

# --- Documentation examples (T-048) ------------------------------------------------------------
# Every ```part block in docs/lang/grammar.md must already be canonical and every ```part-source
# block must parse, checked with the built `cad` (M4: "cad fmt round-trips every example").
if(TARGET cad AND EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-048.md")
  add_test(NAME docs_grammar_examples
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DDOC=${PROJECT_SOURCE_DIR}/docs/lang/grammar.md"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/docs_grammar_examples_work"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_grammar_examples.cmake")
else()
  add_test(NAME docs_grammar_examples
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: docs_grammar_examples needs the cad program and agent-notes/T-048.md"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(docs_grammar_examples PROPERTIES LABELS pending)
endif()

cad_add_test(ops_prism_topology SOURCES unit/ops/prism_topology_test.cpp
             REQUIRES src/cad/ops/prism.hpp)
cad_add_test(ops_make_prism SOURCES unit/ops/make_prism_test.cpp
             REQUIRES src/cad/ops/prism.hpp agent-notes/T-075.md)
cad_add_test(ops_make_prism_simple SOURCES unit/ops/make_prism_simple_test.cpp
             REQUIRES src/cad/ops/prism.hpp agent-notes/T-078.md)
cad_add_test(ops_through_hole SOURCES unit/ops/through_hole_test.cpp
             REQUIRES src/cad/ops/through_hole.hpp agent-notes/T-096.md)
cad_add_test(ops_plate_holes SOURCES unit/ops/plate_holes_test.cpp
             REQUIRES src/cad/ops/plate.hpp agent-notes/T-101.md)
cad_add_test(ops_make_plate SOURCES unit/ops/make_plate_test.cpp
             REQUIRES src/cad/ops/plate.hpp agent-notes/T-103.md)
cad_add_test(ops_boolean_points SOURCES unit/ops/boolean_points_test.cpp
             REQUIRES src/cad/ops/boolean_points.hpp agent-notes/T-113.md)
cad_add_test(model_eval SOURCES unit/model/eval_test.cpp
             REQUIRES src/cad/model/eval.hpp agent-notes/T-097.md)
cad_add_test(model_params SOURCES unit/model/params_test.cpp
             REQUIRES src/cad/model/params.hpp agent-notes/T-107.md)
cad_add_test(model_units SOURCES unit/model/units_test.cpp
             REQUIRES src/cad/model/units.hpp agent-notes/T-111.md)
cad_add_test(model_op_list SOURCES unit/model/op_list_test.cpp
             REQUIRES src/cad/model/op_list.hpp agent-notes/T-118.md)
cad_add_test(model_process SOURCES unit/model/process_test.cpp
             REQUIRES src/cad/model/process.hpp agent-notes/T-119.md)
cad_add_test(model_setups SOURCES unit/model/setups_test.cpp
             REQUIRES src/cad/model/setups.hpp agent-notes/T-120.md)
cad_add_test(ops_make_stock SOURCES unit/ops/make_stock_test.cpp
             REQUIRES src/cad/ops/stock.hpp agent-notes/T-121.md)
cad_add_test(model_op_args SOURCES unit/model/op_args_test.cpp
             REQUIRES src/cad/model/op_args.hpp src/cad/model/setups.hpp agent-notes/T-122.md)
cad_add_test(ops_face_mill SOURCES unit/ops/face_mill_test.cpp
             REQUIRES src/cad/ops/face_mill.hpp src/cad/ops/boolean.hpp agent-notes/T-123.md)
cad_add_test(model_profile SOURCES unit/model/profile_test.cpp
             REQUIRES src/cad/model/profile.hpp src/cad/model/op_args.hpp agent-notes/T-124.md)
cad_add_test(model_profile_slot SOURCES unit/model/profile_slot_test.cpp
             REQUIRES src/cad/model/profile.hpp src/cad/model/op_args.hpp agent-notes/T-211.md)
cad_add_test(model_run_pocket_slot SOURCES unit/model/run_pocket_slot_test.cpp
             REQUIRES src/cad/model/run_pocket.hpp src/cad/geom/slot_ring.hpp agent-notes/T-212.md
                      agent-notes/T-213.md agent-notes/T-214.md)
cad_add_test(model_run_pocket_polygon SOURCES unit/model/run_pocket_polygon_test.cpp
             REQUIRES src/cad/model/run_pocket.hpp src/cad/ops/polygon_pocket.hpp agent-notes/T-220.md
                      agent-notes/T-222.md)
cad_add_test(model_run_pocket_circle SOURCES unit/model/run_pocket_circle_test.cpp
             REQUIRES src/cad/model/run_pocket.hpp src/cad/model/profile_circle.hpp agent-notes/T-207.md)
cad_add_test(model_profile_circle SOURCES unit/model/profile_circle_test.cpp
             REQUIRES src/cad/model/profile_circle.hpp src/cad/model/profile.hpp agent-notes/T-206.md)
cad_add_test(ops_pocket SOURCES unit/ops/pocket_test.cpp
             REQUIRES src/cad/ops/pocket.hpp src/cad/ops/face_mill.hpp src/cad/ops/boolean.hpp agent-notes/T-125.md)
cad_add_test(ops_recess_topology SOURCES unit/ops/recess_topology_test.cpp
             REQUIRES src/cad/ops/recess_topology.hpp agent-notes/T-130.md)
cad_add_test(ops_recess SOURCES unit/ops/recess_test.cpp
             REQUIRES src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-131.md)
cad_add_test(ops_recess_check SOURCES unit/ops/recess_check_test.cpp
             REQUIRES src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-132.md)
cad_add_test(ops_recess_op SOURCES unit/ops/recess_op_test.cpp
             REQUIRES src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-133.md)
cad_add_test(ops_polygon_pocket SOURCES unit/ops/polygon_pocket_test.cpp
             REQUIRES src/cad/ops/polygon_pocket.hpp src/cad/ops/recess_op.hpp src/cad/geom/polygon_ring.hpp
                      src/cad/mesh/curved_mesh.hpp agent-notes/T-220.md)
cad_add_test(ops_slot_pocket SOURCES unit/ops/slot_pocket_test.cpp
             REQUIRES src/cad/ops/recess_op.hpp src/cad/geom/slot_ring.hpp src/cad/mesh/curved_mesh.hpp
                      agent-notes/T-212.md)
cad_add_test(ops_polygon_roles SOURCES unit/ops/polygon_roles_test.cpp
             REQUIRES src/cad/ops/roles.hpp src/cad/geom/polygon_ring.hpp agent-notes/T-221.md)
cad_add_test(ops_slot_roles SOURCES unit/ops/slot_roles_test.cpp
             REQUIRES src/cad/ops/roles.hpp src/cad/geom/slot_ring.hpp src/cad/ops/recess_op.hpp
                      agent-notes/T-213.md)
cad_add_test(ops_roles SOURCES unit/ops/roles_test.cpp
             REQUIRES src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-135.md)
cad_add_test(model_profile_polygon SOURCES unit/model/profile_polygon_test.cpp
             REQUIRES src/cad/model/profile_polygon.hpp src/cad/model/profile.hpp agent-notes/T-219.md)
cad_add_test(model_pattern_circular SOURCES unit/model/pattern_circular_test.cpp
             REQUIRES src/cad/model/pattern_circular.hpp src/cad/model/pattern.hpp agent-notes/T-216.md)
cad_add_test(model_build_part_statement SOURCES unit/model/build_part_statement_test.cpp
             REQUIRES src/cad/model/build.hpp src/cad/model/build_report.hpp src/cad/model/part_statements.hpp
                      agent-notes/T-231.md)
cad_add_test(model_build_statement SOURCES unit/model/build_statement_test.cpp
             REQUIRES src/cad/model/build.hpp src/cad/model/build_report.hpp src/cad/model/op_statements.hpp
                      agent-notes/T-227.md)
cad_add_test(model_op_statements SOURCES unit/model/op_statements_test.cpp
             REQUIRES src/cad/model/op_statements.hpp agent-notes/T-225.md)
cad_add_test(model_part_statements SOURCES unit/model/part_statements_test.cpp
             REQUIRES src/cad/model/part_statements.hpp src/cad/model/op_statements.hpp agent-notes/T-229.md)
cad_add_test(model_pattern_points SOURCES unit/model/pattern_points_test.cpp
             REQUIRES src/cad/model/pattern_points.hpp src/cad/model/pattern.hpp agent-notes/T-228.md)
cad_add_test(model_pattern_skip SOURCES unit/model/pattern_skip_test.cpp
             REQUIRES src/cad/model/pattern_skip.hpp src/cad/model/pattern.hpp agent-notes/T-224.md)
cad_add_test(model_pattern SOURCES unit/model/pattern_test.cpp
             REQUIRES src/cad/model/pattern.hpp src/cad/model/op_args.hpp agent-notes/T-126.md)
cad_add_test(model_hole SOURCES unit/model/hole_test.cpp
             REQUIRES src/cad/model/hole.hpp agent-notes/T-134.md)
cad_add_test(model_run_ops SOURCES unit/model/run_ops_test.cpp
             REQUIRES src/cad/model/run_ops.hpp src/cad/model/hole.hpp src/cad/ops/roles.hpp src/cad/naming/split_names.hpp agent-notes/T-136.md)
cad_add_test(model_run_pocket SOURCES unit/model/run_pocket_test.cpp
             REQUIRES src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-139.md)
cad_add_test(model_run_hole_circular SOURCES unit/model/run_hole_circular_test.cpp
             REQUIRES src/cad/model/run_hole.hpp src/cad/model/pattern_circular.hpp src/cad/model/build.hpp
                      agent-notes/T-216.md agent-notes/T-218.md)
cad_add_test(model_run_hole_points SOURCES unit/model/run_hole_points_test.cpp
             REQUIRES src/cad/model/run_hole.hpp src/cad/model/pattern_points.hpp src/cad/model/build.hpp
                      agent-notes/T-230.md)
cad_add_test(model_run_hole_skip SOURCES unit/model/run_hole_skip_test.cpp
             REQUIRES src/cad/model/run_hole.hpp src/cad/model/pattern_skip.hpp src/cad/model/build.hpp
                      agent-notes/T-226.md)
cad_add_test(model_run_hole SOURCES unit/model/run_hole_test.cpp
             REQUIRES src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp
                      src/cad/model/hole.hpp src/cad/naming/split_names.hpp src/cad/ops/roles.hpp
                      src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-140.md)
cad_add_test(model_build SOURCES unit/model/build_test.cpp
             REQUIRES src/cad/model/build.hpp src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp
                      src/cad/model/run_ops.hpp src/cad/model/hole.hpp src/cad/naming/split_names.hpp
                      src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp
                      src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp
                      agent-notes/T-141.md)
cad_add_test(model_materials SOURCES unit/model/materials_test.cpp
             REQUIRES src/cad/model/materials.hpp agent-notes/T-181.md)
cad_add_test(model_build_report SOURCES unit/model/build_report_test.cpp
             REQUIRES src/cad/model/build_report.hpp src/cad/mesh/part_mesh.hpp agent-notes/T-189.md)
cad_add_test(model_error_names SOURCES unit/model/error_names_test.cpp
             REQUIRES src/cad/model/error_names.hpp src/cad/model/build.hpp src/cad/model/run_hole.hpp
                      src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-142.md)
cad_add_test(ops_error_names SOURCES unit/ops/error_names_test.cpp
             REQUIRES src/cad/ops/error_names.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp
                      src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp
                      agent-notes/T-143.md)
cad_add_test(cli_build_errors SOURCES unit/cli/build_errors_test.cpp
             REQUIRES src/cad/cli/build_errors.hpp src/cad/model/error_names.hpp src/cad/ops/error_names.hpp
                      src/cad/model/build.hpp src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp
                      src/cad/model/run_ops.hpp src/cad/model/hole.hpp src/cad/naming/split_names.hpp
                      src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp
                      src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp
                      agent-notes/T-144.md)
cad_add_test(cli_build_cmd SOURCES unit/cli/build_cmd_test.cpp
             REQUIRES src/cad/cli/build_cmd.hpp src/cad/mesh/curved_mesh.hpp src/cad/mesh/edge_samples.hpp
                      src/cad/model/build.hpp src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp
                      src/cad/model/run_ops.hpp src/cad/model/hole.hpp src/cad/naming/split_names.hpp
                      src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp
                      src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp
                      agent-notes/T-145.md)
cad_add_test(cli_build_run SOURCES unit/cli/build_run_test.cpp
             REQUIRES src/cad/cli/build_run.hpp src/cad/cli/build_cmd.hpp src/cad/cli/build_errors.hpp
                      src/cad/model/error_names.hpp src/cad/ops/error_names.hpp src/cad/mesh/curved_mesh.hpp
                      src/cad/mesh/edge_samples.hpp src/cad/model/build.hpp src/cad/model/run_hole.hpp
                      src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-146.md)
# --- diff ---------------------------------------------------------------------------------------
cad_add_test(diff_stmt_text SOURCES unit/diff/stmt_text_test.cpp
             REQUIRES src/cad/diff/stmt_text.hpp agent-notes/T-148.md)
cad_add_test(diff_stmt_key SOURCES unit/diff/stmt_key_test.cpp
             REQUIRES src/cad/diff/stmt_key.hpp agent-notes/T-149.md)
cad_add_test(diff_tree_diff SOURCES unit/diff/tree_diff_test.cpp
             REQUIRES src/cad/diff/tree_diff.hpp src/cad/diff/stmt_key.hpp src/cad/diff/stmt_text.hpp
                      agent-notes/T-150.md)
cad_add_test(diff_identity_diff SOURCES unit/diff/identity_diff_test.cpp
             REQUIRES src/cad/diff/identity_diff.hpp agent-notes/T-172.md)
cad_add_test(diff_identity_text SOURCES unit/diff/identity_text_test.cpp
             REQUIRES src/cad/diff/identity_text.hpp src/cad/diff/identity_diff.hpp agent-notes/T-173.md)
cad_add_test(diff_tree_diff_rename SOURCES unit/diff/tree_diff_rename_test.cpp
             REQUIRES src/cad/diff/tree_diff.hpp src/cad/diff/diff_text.hpp agent-notes/T-185.md)
cad_add_test(diff_merge_order SOURCES unit/diff/merge_order_test.cpp
             REQUIRES src/cad/diff/merge_order.hpp agent-notes/T-195.md)
cad_add_test(diff_block_match SOURCES unit/diff/block_match_test.cpp
             REQUIRES src/cad/diff/block_match.hpp agent-notes/T-196.md)
cad_add_test(diff_merge3 SOURCES unit/diff/merge3_test.cpp
             REQUIRES src/cad/diff/merge3.hpp src/cad/diff/block_match.hpp src/cad/diff/merge_order.hpp
                      agent-notes/T-197.md)
cad_add_test(diff_merge_text SOURCES unit/diff/merge_text_test.cpp
             REQUIRES src/cad/diff/merge_text.hpp src/cad/diff/merge3.hpp agent-notes/T-198.md)
cad_add_test(diff_merge_report SOURCES unit/diff/merge_report_test.cpp
             REQUIRES src/cad/diff/merge_report.hpp src/cad/diff/merge3.hpp agent-notes/T-199.md)
cad_add_test(diff_rename_hints SOURCES unit/diff/rename_hints_test.cpp
             REQUIRES src/cad/diff/rename_hints.hpp src/cad/diff/block_match.hpp agent-notes/T-203.md)
cad_add_test(diff_diff_text SOURCES unit/diff/diff_text_test.cpp
             REQUIRES src/cad/diff/diff_text.hpp src/cad/diff/tree_diff.hpp src/cad/diff/stmt_key.hpp
                      src/cad/diff/stmt_text.hpp agent-notes/T-151.md)
cad_add_test(cli_diff_faces SOURCES unit/cli/diff_faces_test.cpp
             REQUIRES src/cad/cli/diff_cmd.hpp src/cad/diff/identity_text.hpp src/cad/diff/identity_diff.hpp
                      agent-notes/T-175.md)
cad_add_test(cli_check_diff SOURCES unit/cli/check_diff_test.cpp
             REQUIRES src/cad/cli/check_diff.hpp src/cad/check/report.hpp src/cad/check/result.hpp
                      agent-notes/T-176.md)
cad_add_test(cli_diff_checks SOURCES unit/cli/diff_checks_test.cpp
             REQUIRES src/cad/cli/diff_cmd.hpp src/cad/cli/check_diff.hpp agent-notes/T-177.md)
cad_add_test(cli_names_cmd SOURCES unit/cli/names_cmd_test.cpp
             REQUIRES src/cad/cli/names_cmd.hpp agent-notes/T-179.md)
cad_add_test(cli_names_args SOURCES unit/cli/names_args_test.cpp
             REQUIRES src/cad/cli/names_cmd.hpp agent-notes/T-180.md)
cad_add_test(cli_diff_geometry SOURCES unit/cli/diff_geometry_test.cpp
             REQUIRES src/cad/cli/diff_cmd.hpp src/cad/model/materials.hpp agent-notes/T-182.md)
cad_add_test(cli_explain_cmd SOURCES unit/cli/explain_cmd_test.cpp
             REQUIRES src/cad/cli/explain_cmd.hpp agent-notes/T-183.md)
cad_add_test(cli_explain_args SOURCES unit/cli/explain_args_test.cpp
             REQUIRES src/cad/cli/explain_cmd.hpp agent-notes/T-184.md)
cad_add_test(cli_merge_cmd SOURCES unit/cli/merge_cmd_test.cpp
             REQUIRES src/cad/cli/merge_cmd.hpp src/cad/diff/merge_text.hpp src/cad/diff/merge_report.hpp
                      src/cad/diff/merge3.hpp agent-notes/T-200.md)
cad_add_test(cli_merge_check SOURCES unit/cli/merge_check_test.cpp
             REQUIRES src/cad/cli/merge_check.hpp agent-notes/T-201.md)
cad_add_test(cli_diff_hints SOURCES unit/cli/diff_hints_test.cpp
             REQUIRES src/cad/cli/diff_cmd.hpp src/cad/diff/rename_hints.hpp agent-notes/T-204.md)
cad_add_test(cli_merge_path SOURCES unit/cli/merge_path_test.cpp
             REQUIRES src/cad/cli/merge_cmd.hpp agent-notes/T-205.md)
cad_add_test(cli_mv_cmd SOURCES unit/cli/mv_cmd_test.cpp
             REQUIRES src/cad/cli/mv_cmd.hpp agent-notes/T-187.md)
cad_add_test(cli_diff_renames SOURCES unit/cli/diff_renames_test.cpp
             REQUIRES src/cad/diff/renames.hpp src/cad/cli/diff_cmd.hpp agent-notes/T-186.md)
cad_add_test(cli_diff_cmd SOURCES unit/cli/diff_cmd_test.cpp
             REQUIRES src/cad/cli/diff_cmd.hpp src/cad/diff/diff_text.hpp src/cad/diff/tree_diff.hpp
                      src/cad/diff/stmt_key.hpp src/cad/diff/stmt_text.hpp agent-notes/T-152.md)
# --- check --------------------------------------------------------------------------------------
cad_add_test(check_rules SOURCES unit/check/rules_test.cpp
             REQUIRES src/cad/check/rules.hpp agent-notes/T-153.md)
cad_add_test(check_corners SOURCES unit/check/corners_test.cpp
             REQUIRES src/cad/check/corners.hpp src/cad/model/build.hpp src/cad/model/run_hole.hpp
                      src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-154.md)
cad_add_test(check_corner_rules SOURCES unit/check/corner_rules_test.cpp
             REQUIRES src/cad/check/corner_rules.hpp src/cad/check/result.hpp src/cad/check/corners.hpp
                      src/cad/check/rules.hpp src/cad/model/build.hpp src/cad/model/run_hole.hpp
                      src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-155.md)
cad_add_test(check_round_wall SOURCES unit/check/round_wall_test.cpp
             REQUIRES src/cad/check/corner_rules.hpp src/cad/check/run_checks.hpp
                      src/cad/model/profile_circle.hpp agent-notes/T-208.md)
cad_add_test(check_round_wall_thickness SOURCES unit/check/round_wall_thickness_test.cpp
             REQUIRES src/cad/check/thickness.hpp src/cad/model/profile_circle.hpp agent-notes/T-209.md)
cad_add_test(mesh_ray_cast SOURCES unit/mesh/ray_cast_test.cpp
             REQUIRES src/cad/mesh/ray_cast.hpp agent-notes/T-156.md)
cad_add_test(check_run_checks_reach SOURCES unit/check/run_checks_reach_test.cpp
             REQUIRES src/cad/check/run_checks.hpp src/cad/check/reach.hpp agent-notes/T-233.md)
cad_add_test(check_reach SOURCES unit/check/reach_test.cpp
             REQUIRES src/cad/check/reach.hpp src/cad/model/build.hpp agent-notes/T-232.md)
cad_add_test(check_slot_end_thickness SOURCES unit/check/slot_end_thickness_test.cpp
             REQUIRES src/cad/check/thickness.hpp src/cad/ops/roles.hpp agent-notes/T-215.md)
cad_add_test(check_thickness SOURCES unit/check/thickness_test.cpp
             REQUIRES src/cad/check/thickness.hpp src/cad/check/result.hpp src/cad/check/rules.hpp
                      src/cad/mesh/ray_cast.hpp src/cad/mesh/curved_mesh.hpp src/cad/mesh/edge_samples.hpp
                      src/cad/model/build.hpp src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp
                      src/cad/model/run_ops.hpp src/cad/model/hole.hpp src/cad/naming/split_names.hpp
                      src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp
                      src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp
                      agent-notes/T-157.md)
cad_add_test(check_holes SOURCES unit/check/holes_test.cpp
             REQUIRES src/cad/check/holes.hpp src/cad/check/result.hpp src/cad/check/rules.hpp
                      src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp
                      src/cad/model/hole.hpp src/cad/naming/split_names.hpp src/cad/ops/roles.hpp
                      src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-158.md)
cad_add_test(check_run_checks SOURCES unit/check/run_checks_test.cpp
             REQUIRES src/cad/check/run_checks.hpp src/cad/check/corner_rules.hpp src/cad/check/corners.hpp
                      src/cad/check/thickness.hpp src/cad/check/holes.hpp src/cad/check/result.hpp
                      src/cad/check/rules.hpp src/cad/mesh/ray_cast.hpp src/cad/mesh/curved_mesh.hpp
                      src/cad/mesh/edge_samples.hpp src/cad/model/build.hpp src/cad/model/run_hole.hpp
                      src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp src/cad/model/hole.hpp
                      src/cad/naming/split_names.hpp src/cad/ops/roles.hpp src/cad/ops/recess_op.hpp
                      src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp src/cad/ops/recess_topology.hpp
                      src/cad/geom/ring2.hpp agent-notes/T-159.md)
cad_add_test(check_report SOURCES unit/check/report_test.cpp
             REQUIRES src/cad/check/report.hpp src/cad/check/result.hpp agent-notes/T-160.md)
cad_add_test(cli_export_cmd SOURCES unit/cli/export_cmd_test.cpp
             REQUIRES src/cad/cli/export_cmd.hpp agent-notes/T-170.md)
cad_add_test(cli_export_run SOURCES unit/cli/export_run_test.cpp
             REQUIRES src/cad/cli/export_run.hpp src/cad/cli/export_cmd.hpp src/cad/io/step_part.hpp
                      src/cad/io/step_brep.hpp src/cad/io/step_brep_edges.hpp src/cad/io/step_geometry.hpp
                      src/cad/io/step_file.hpp src/cad/io/step_text.hpp src/cad/cli/check_cmd.hpp
                      src/cad/cli/build_run.hpp src/cad/cli/build_cmd.hpp src/cad/cli/build_errors.hpp
                      agent-notes/T-171.md)
cad_add_test(cli_export_dxf SOURCES unit/cli/export_dxf_test.cpp
             REQUIRES src/cad/cli/export_dxf.hpp src/cad/io/dxf_face.hpp src/cad/io/dxf.hpp
                      agent-notes/T-193.md)
cad_add_test(cli_export_dxf_args SOURCES unit/cli/export_dxf_args_test.cpp
             REQUIRES src/cad/cli/export_dxf.hpp src/cad/io/dxf_face.hpp src/cad/io/dxf.hpp
                      src/cad/cli/export_run.hpp src/cad/cli/export_cmd.hpp agent-notes/T-194.md)
cad_add_test(cli_check_cmd SOURCES unit/cli/check_cmd_test.cpp
             REQUIRES src/cad/cli/check_cmd.hpp src/cad/cli/build_run.hpp src/cad/cli/build_cmd.hpp
                      src/cad/cli/build_errors.hpp src/cad/check/report.hpp src/cad/check/run_checks.hpp
                      src/cad/check/corner_rules.hpp src/cad/check/corners.hpp src/cad/check/thickness.hpp
                      src/cad/check/holes.hpp src/cad/check/result.hpp src/cad/check/rules.hpp
                      src/cad/model/error_names.hpp src/cad/ops/error_names.hpp src/cad/mesh/ray_cast.hpp
                      src/cad/mesh/curved_mesh.hpp src/cad/mesh/edge_samples.hpp src/cad/model/build.hpp
                      src/cad/model/run_hole.hpp src/cad/model/run_pocket.hpp src/cad/model/run_ops.hpp
                      src/cad/model/hole.hpp src/cad/naming/split_names.hpp src/cad/ops/roles.hpp
                      src/cad/ops/recess_op.hpp src/cad/ops/recess_check.hpp src/cad/ops/recess.hpp
                      src/cad/ops/recess_topology.hpp src/cad/geom/ring2.hpp agent-notes/T-161.md)
cad_add_test(naming_face_names SOURCES unit/naming/face_names_test.cpp
             REQUIRES src/cad/naming/face_names.hpp agent-notes/T-127.md)
cad_add_test(naming_split_names SOURCES unit/naming/split_names_test.cpp
             REQUIRES src/cad/naming/split_names.hpp agent-notes/T-128.md)
cad_add_test(ops_boolean_segments SOURCES unit/ops/boolean_segments_test.cpp
             REQUIRES src/cad/ops/boolean_points.hpp src/cad/ops/boolean_segments.hpp agent-notes/T-114.md)
cad_add_test(ops_boolean_pieces SOURCES unit/ops/boolean_pieces_test.cpp
             REQUIRES src/cad/math/split_polygon.hpp src/cad/ops/boolean_points.hpp src/cad/ops/boolean_segments.hpp
                      src/cad/ops/boolean_pieces.hpp agent-notes/T-115.md)
cad_add_test(ops_boolean_classify SOURCES unit/ops/boolean_classify_test.cpp
             REQUIRES src/cad/math/split_polygon.hpp src/cad/ops/boolean_points.hpp src/cad/ops/boolean_segments.hpp
                      src/cad/ops/boolean_pieces.hpp src/cad/ops/boolean_classify.hpp agent-notes/T-116.md)
cad_add_test(ops_boolean SOURCES unit/ops/boolean_test.cpp
             REQUIRES src/cad/math/split_polygon.hpp src/cad/ops/boolean_points.hpp src/cad/ops/boolean_segments.hpp
                      src/cad/ops/boolean_pieces.hpp src/cad/ops/boolean_classify.hpp src/cad/ops/boolean.hpp
                      agent-notes/T-117.md)
cad_add_test(check_drill_sizes SOURCES unit/check/drill_sizes_test.cpp
             REQUIRES src/cad/check/drill_sizes.hpp agent-notes/T-234.md)
cad_add_test(geom_rounded_polygon_ring SOURCES unit/geom/rounded_polygon_ring_test.cpp
             REQUIRES src/cad/geom/rounded_polygon_ring.hpp src/cad/geom/polygon_ring.hpp src/cad/ops/recess.hpp
                      src/cad/mesh/curved_mesh.hpp agent-notes/T-235.md)
cad_add_test(ops_rounded_polygon_pocket SOURCES unit/ops/rounded_polygon_pocket_test.cpp
             REQUIRES src/cad/ops/polygon_pocket.hpp src/cad/geom/rounded_polygon_ring.hpp agent-notes/T-236.md)
cad_add_test(ops_extrude SOURCES unit/ops/extrude_test.cpp
             REQUIRES src/cad/ops/extrude.hpp src/cad/ops/prism.hpp src/cad/geom/polygon_ring.hpp
                      src/cad/mesh/curved_mesh.hpp agent-notes/T-237.md)
cad_add_test(ops_rounded_polygon_roles SOURCES unit/ops/rounded_polygon_roles_test.cpp
             REQUIRES src/cad/ops/roles.hpp src/cad/ops/polygon_pocket.hpp agent-notes/T-238.md)
cad_add_test(ops_extrude_roles SOURCES unit/ops/extrude_roles_test.cpp
             REQUIRES src/cad/ops/extrude_roles.hpp src/cad/ops/extrude.hpp agent-notes/T-239.md)
cad_add_test(model_run_pocket_rounded_polygon SOURCES unit/model/run_pocket_rounded_polygon_test.cpp
             REQUIRES src/cad/model/run_pocket.hpp src/cad/ops/polygon_pocket.hpp src/cad/ops/roles.hpp
                      agent-notes/T-240.md)
cad_add_test(model_extrude_plane SOURCES unit/model/extrude_plane_test.cpp
             REQUIRES src/cad/model/extrude_plane.hpp src/cad/model/op_args.hpp agent-notes/T-241.md)
cad_add_test(model_run_extrude SOURCES unit/model/run_extrude_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp src/cad/model/extrude_plane.hpp src/cad/ops/extrude_roles.hpp
                      agent-notes/T-242.md)
cad_add_test(check_hole_drill_size SOURCES unit/check/hole_drill_size_test.cpp
             REQUIRES src/cad/check/holes.hpp src/cad/check/drill_sizes.hpp agent-notes/T-243.md)
cad_add_test(model_build_extrude SOURCES unit/model/build_extrude_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp agent-notes/T-244.md)
cad_add_test(check_report_size SOURCES unit/check/report_size_test.cpp
             REQUIRES src/cad/check/report.hpp src/cad/check/result.hpp agent-notes/T-245.md)
cad_add_test(model_build_report_extrude SOURCES unit/model/build_report_extrude_test.cpp
             REQUIRES src/cad/model/build_report.hpp src/cad/ops/error_names.hpp src/cad/ops/extrude.hpp
                      agent-notes/T-246.md)
cad_add_test(check_run_checks_no_process SOURCES unit/check/run_checks_no_process_test.cpp
             REQUIRES src/cad/check/run_checks.hpp src/cad/check/reach.hpp agent-notes/T-247.md)
cad_add_test(cli_check_no_process SOURCES unit/cli/check_no_process_test.cpp
             REQUIRES src/cad/cli/check_cmd.hpp src/cad/check/run_checks.hpp agent-notes/T-248.md)
cad_add_test(ops_ring_prism SOURCES unit/ops/ring_prism_test.cpp
             REQUIRES src/cad/ops/ring_prism.hpp src/cad/geom/rounded_polygon_ring.hpp src/cad/mesh/curved_mesh.hpp
                      agent-notes/T-249.md)
cad_add_test(ops_ring_prism_two SOURCES unit/ops/ring_prism_two_test.cpp REQUIRES agent-notes/T-397.md)
cad_add_test(ops_outline_pocket SOURCES unit/ops/outline_pocket_test.cpp REQUIRES src/cad/ops/outline_pocket.hpp src/cad/geom/outline_ring.hpp agent-notes/T-393.md agent-notes/T-400.md)
cad_add_test(check_rules_drill SOURCES unit/check/rules_drill_test.cpp
             REQUIRES src/cad/check/rules.hpp src/cad/check/drill_sizes.hpp agent-notes/T-250.md)
cad_add_test(ops_extrude_ring_roles SOURCES unit/ops/extrude_ring_roles_test.cpp
             REQUIRES src/cad/ops/extrude_roles.hpp src/cad/ops/ring_prism.hpp agent-notes/T-251.md)
cad_add_test(check_hole_drill_table SOURCES unit/check/hole_drill_table_test.cpp
             REQUIRES src/cad/check/holes.hpp src/cad/check/drill_sizes.hpp agent-notes/T-252.md)
cad_add_test(ops_extrude_rect SOURCES unit/ops/extrude_rect_test.cpp
             REQUIRES src/cad/ops/extrude_rect.hpp src/cad/ops/ring_prism.hpp src/cad/ops/extrude_roles.hpp
                      agent-notes/T-253.md)
cad_add_test(cli_check_drill_table SOURCES unit/cli/check_drill_table_test.cpp
             REQUIRES src/cad/cli/check_cmd.hpp src/cad/model/part_statements.hpp src/cad/check/rules.hpp
                      agent-notes/T-254.md)
cad_add_test(model_run_extrude_rounded SOURCES unit/model/run_extrude_rounded_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp src/cad/ops/extrude_rect.hpp src/cad/ops/extrude_roles.hpp
                      agent-notes/T-255.md)
cad_add_test(ops_extrude_rounded_polygon SOURCES unit/ops/extrude_rounded_polygon_test.cpp
             REQUIRES src/cad/ops/extrude_rounded_polygon.hpp src/cad/ops/ring_prism.hpp
                      src/cad/geom/rounded_polygon_ring.hpp agent-notes/T-256.md)
cad_add_test(model_run_extrude_rounded_polygon SOURCES unit/model/run_extrude_rounded_polygon_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp src/cad/ops/extrude_rounded_polygon.hpp agent-notes/T-257.md)
cad_add_test(geom_meet2 SOURCES unit/geom/meet2_test.cpp REQUIRES src/cad/geom/meet2.hpp agent-notes/T-392.md)
cad_add_test(geom_outline_ring SOURCES unit/geom/outline_ring_test.cpp REQUIRES src/cad/geom/outline_ring.hpp agent-notes/T-393.md)
cad_add_test(geom_outline_ring_crossing SOURCES unit/geom/outline_ring_crossing_test.cpp REQUIRES src/cad/geom/outline_ring.hpp src/cad/geom/meet2.hpp agent-notes/T-392.md agent-notes/T-393.md agent-notes/T-394.md)
cad_add_test(geom_path_points SOURCES unit/geom/path_points_test.cpp REQUIRES src/cad/geom/path_points.hpp agent-notes/T-403.md)
cad_add_test(io_png SOURCES unit/io/png_test.cpp REQUIRES src/cad/io/png.hpp agent-notes/T-408.md)
cad_add_test(io_deflate SOURCES unit/io/deflate_test.cpp REQUIRES src/cad/io/deflate.hpp agent-notes/T-418.md)
cad_add_test(io_png_deflate SOURCES unit/io/png_deflate_test.cpp REQUIRES src/cad/io/png.hpp src/cad/io/deflate.hpp agent-notes/T-408.md agent-notes/T-418.md agent-notes/T-419.md)
cad_add_test(io_zip_deflate SOURCES unit/io/zip_deflate_test.cpp REQUIRES src/cad/io/deflate.hpp agent-notes/T-418.md agent-notes/T-420.md)
cad_add_test(io_threemf_deflate SOURCES unit/io/threemf_deflate_test.cpp REQUIRES src/cad/io/deflate.hpp agent-notes/T-420.md agent-notes/T-421.md)
cad_add_test(mesh_raster SOURCES unit/mesh/raster_test.cpp REQUIRES src/cad/mesh/raster.hpp agent-notes/T-409.md)
cad_add_test(mesh_render SOURCES unit/mesh/render_test.cpp REQUIRES src/cad/mesh/render.hpp src/cad/mesh/raster.hpp agent-notes/T-409.md agent-notes/T-410.md)
cad_add_test(mesh_outline SOURCES unit/mesh/outline_test.cpp REQUIRES src/cad/mesh/outline.hpp agent-notes/T-413.md)
cad_add_test(mesh_raster_shared_edge SOURCES unit/mesh/raster_shared_edge_test.cpp REQUIRES agent-notes/T-422.md)
cad_add_test(model_build_removed SOURCES unit/model/build_removed_test.cpp REQUIRES agent-notes/T-423.md)
cad_add_test(model_build_report_removed SOURCES unit/model/build_report_removed_test.cpp REQUIRES agent-notes/T-423.md agent-notes/T-424.md)
cad_add_test(mesh_render_fit SOURCES unit/mesh/render_fit_test.cpp REQUIRES agent-notes/T-425.md)
cad_add_test(mesh_render_diff SOURCES unit/mesh/render_diff_test.cpp REQUIRES src/cad/mesh/render_diff.hpp agent-notes/T-425.md agent-notes/T-426.md)
cad_add_test(cli_render_diff_args SOURCES unit/cli/render_diff_args_test.cpp REQUIRES agent-notes/T-427.md)
cad_add_test(cli_render_diff SOURCES unit/cli/render_diff_cmd_test.cpp REQUIRES src/cad/cli/render_diff_cmd.hpp src/cad/mesh/render_diff.hpp agent-notes/T-425.md agent-notes/T-426.md agent-notes/T-427.md agent-notes/T-428.md)
cad_add_test(ops_through_exit SOURCES unit/ops/through_exit_test.cpp REQUIRES src/cad/ops/through_exit.hpp agent-notes/T-431.md)
cad_add_test(ops_through_recess SOURCES unit/ops/through_recess_test.cpp REQUIRES src/cad/ops/through_recess.hpp agent-notes/T-432.md)
cad_add_test(ops_through_check SOURCES unit/ops/through_check_test.cpp REQUIRES src/cad/ops/through_check.hpp src/cad/ops/through_exit.hpp agent-notes/T-430.md agent-notes/T-431.md)
cad_add_test(ops_round_hole_through SOURCES unit/ops/round_hole_through_test.cpp REQUIRES src/cad/ops/through_check.hpp src/cad/ops/through_exit.hpp src/cad/ops/through_recess.hpp agent-notes/T-433.md)
cad_add_test(topo_compact SOURCES unit/topo/compact_test.cpp REQUIRES src/cad/topo/compact.hpp agent-notes/T-435.md)
cad_add_test(model_build_compact SOURCES unit/model/build_compact_test.cpp REQUIRES src/cad/topo/compact.hpp agent-notes/T-435.md agent-notes/T-436.md)
cad_add_test(model_run_hole_through SOURCES unit/model/run_hole_through_test.cpp REQUIRES src/cad/ops/through_check.hpp src/cad/topo/compact.hpp agent-notes/T-433.md agent-notes/T-436.md agent-notes/T-434.md)
cad_add_test(check_holes_through SOURCES unit/check/holes_through_test.cpp REQUIRES src/cad/ops/through_check.hpp src/cad/topo/compact.hpp agent-notes/T-434.md agent-notes/T-437.md)
cad_add_test(check_holes_skip SOURCES unit/check/holes_skip_test.cpp REQUIRES agent-notes/T-438.md)
cad_add_test(cli_render SOURCES unit/cli/render_cmd_test.cpp REQUIRES src/cad/cli/render_cmd.hpp src/cad/mesh/render.hpp src/cad/mesh/raster.hpp src/cad/io/png.hpp agent-notes/T-408.md agent-notes/T-409.md agent-notes/T-410.md agent-notes/T-411.md)
cad_add_test(cli_render_outline SOURCES unit/cli/render_outline_test.cpp REQUIRES src/cad/cli/render_cmd.hpp src/cad/mesh/outline.hpp src/cad/mesh/render.hpp agent-notes/T-411.md agent-notes/T-413.md agent-notes/T-414.md)
cad_add_test(cli_render_png SOURCES unit/cli/render_png_test.cpp REQUIRES src/cad/cli/render_cmd.hpp src/cad/mesh/outline.hpp agent-notes/T-414.md agent-notes/T-415.md)
cad_add_test(cli_asm_render SOURCES unit/cli/asm_render_test.cpp REQUIRES src/cad/cli/asm_render.hpp agent-notes/T-415.md agent-notes/T-416.md)
cad_add_test(ops_extrude_outline SOURCES unit/ops/extrude_outline_test.cpp REQUIRES src/cad/ops/extrude_outline.hpp src/cad/geom/outline_ring.hpp agent-notes/T-393.md agent-notes/T-396.md)
cad_add_test(geom_arc_extent SOURCES unit/geom/arc_extent_test.cpp
             REQUIRES src/cad/geom/arc_extent.hpp src/cad/geom/bounds.hpp agent-notes/T-258.md)
cad_add_test(ops_recess_arc_box SOURCES unit/ops/recess_arc_box_test.cpp
             REQUIRES src/cad/ops/recess_check.hpp src/cad/geom/arc_extent.hpp src/cad/ops/ring_prism.hpp
                      src/cad/model/run_extrude.hpp agent-notes/T-259.md)
cad_add_test(ops_extrude_slot SOURCES unit/ops/extrude_slot_test.cpp
             REQUIRES src/cad/ops/extrude_slot.hpp src/cad/ops/ring_prism.hpp src/cad/geom/slot_ring.hpp
                      agent-notes/T-260.md)
cad_add_test(ops_cylinder_solid SOURCES unit/ops/cylinder_solid_test.cpp
             REQUIRES src/cad/ops/cylinder_solid.hpp src/cad/mesh/curved_mesh.hpp agent-notes/T-261.md)
cad_add_test(ops_recess_disc SOURCES unit/ops/recess_disc_test.cpp
             REQUIRES src/cad/ops/recess_check.hpp src/cad/ops/cylinder_solid.hpp src/cad/geom/arc_extent.hpp
                      agent-notes/T-262.md)
cad_add_test(model_run_extrude_slot SOURCES unit/model/run_extrude_slot_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp src/cad/ops/extrude_slot.hpp agent-notes/T-263.md)
cad_add_test(ops_extrude_circle SOURCES unit/ops/extrude_circle_test.cpp
             REQUIRES src/cad/ops/extrude_circle.hpp src/cad/ops/cylinder_solid.hpp agent-notes/T-264.md)
cad_add_test(model_run_extrude_circle SOURCES unit/model/run_extrude_circle_test.cpp
             REQUIRES src/cad/model/run_extrude.hpp src/cad/ops/extrude_circle.hpp src/cad/ops/extrude_slot.hpp
                      agent-notes/T-265.md)
cad_add_test(ops_recess_op_disc SOURCES unit/ops/recess_op_disc_test.cpp
             REQUIRES src/cad/ops/recess_op.hpp src/cad/ops/cylinder_solid.hpp src/cad/geom/arc_extent.hpp
                      agent-notes/T-266.md)
cad_add_test(check_rules_tap SOURCES unit/check/rules_tap_test.cpp
             REQUIRES src/cad/check/rules.hpp src/cad/model/hole.hpp agent-notes/T-267.md)
cad_add_test(check_report_tap SOURCES unit/check/report_tap_test.cpp
             REQUIRES src/cad/check/report.hpp src/cad/check/result.hpp agent-notes/T-268.md)
cad_add_test(check_hole_tap_table SOURCES unit/check/hole_tap_table_test.cpp
             REQUIRES src/cad/check/holes.hpp src/cad/check/rules.hpp agent-notes/T-269.md)
cad_add_test(cli_check_tap_table SOURCES unit/cli/check_tap_table_test.cpp
             REQUIRES src/cad/cli/check_cmd.hpp src/cad/model/part_statements.hpp src/cad/check/rules.hpp
                      agent-notes/T-270.md)
cad_add_test(ops_block_box SOURCES unit/ops/block_box_test.cpp
             REQUIRES src/cad/ops/block_box.hpp agent-notes/T-271.md)
cad_add_test(ops_contour_roles SOURCES unit/ops/contour_roles_test.cpp
             REQUIRES src/cad/ops/contour_roles.hpp agent-notes/T-272.md)
cad_add_test(model_profile_shape SOURCES unit/model/profile_shape_test.cpp
             REQUIRES src/cad/model/profile_shape.hpp agent-notes/T-273.md)
cad_add_test(model_profile_solid SOURCES unit/model/profile_solid_test.cpp
             REQUIRES src/cad/model/profile_solid.hpp src/cad/model/profile_shape.hpp agent-notes/T-274.md)
cad_add_test(model_run_contour SOURCES unit/model/run_contour_test.cpp
             REQUIRES src/cad/model/run_contour.hpp src/cad/model/profile_solid.hpp agent-notes/T-275.md)
cad_add_test(model_build_report_contour SOURCES unit/model/build_report_contour_test.cpp
             REQUIRES src/cad/model/build_report.hpp agent-notes/T-277.md)
cad_add_test(model_build_contour SOURCES unit/model/build_contour_test.cpp
             REQUIRES src/cad/model/build.hpp src/cad/model/run_contour.hpp agent-notes/T-276.md)
cad_add_test(geom_filleted_polygon_ring SOURCES unit/geom/filleted_polygon_ring_test.cpp
             REQUIRES src/cad/geom/filleted_polygon_ring.hpp agent-notes/T-278.md)
cad_add_test(ops_ring_prism_cw SOURCES unit/ops/ring_prism_cw_test.cpp
             REQUIRES src/cad/ops/ring_prism.hpp src/cad/geom/filleted_polygon_ring.hpp agent-notes/T-279.md)
cad_add_test(ops_outline_corners SOURCES unit/ops/outline_corners_test.cpp
             REQUIRES src/cad/ops/extrude_rounded_polygon.hpp src/cad/geom/filleted_polygon_ring.hpp
                      src/cad/model/run_contour.hpp agent-notes/T-280.md)
cad_add_test(ops_shaft_solid SOURCES unit/ops/shaft_solid_test.cpp
             REQUIRES src/cad/ops/shaft_solid.hpp agent-notes/T-281.md)
cad_add_test(ops_shaft_roles SOURCES unit/ops/shaft_roles_test.cpp
             REQUIRES src/cad/ops/shaft_roles.hpp agent-notes/T-282.md)
cad_add_test(model_profile_stair SOURCES unit/model/profile_stair_test.cpp
             REQUIRES src/cad/model/profile_stair.hpp src/cad/ops/shaft_solid.hpp agent-notes/T-283.md)
cad_add_test(model_run_revolve SOURCES unit/model/run_revolve_test.cpp
             REQUIRES src/cad/model/run_revolve.hpp src/cad/model/profile_stair.hpp src/cad/ops/shaft_roles.hpp
                      agent-notes/T-284.md)
cad_add_test(model_build_report_revolve SOURCES unit/model/build_report_revolve_test.cpp
             REQUIRES src/cad/model/build_report.hpp agent-notes/T-285.md)
cad_add_test(model_build_revolve SOURCES unit/model/build_revolve_test.cpp
             REQUIRES src/cad/model/build.hpp src/cad/model/run_revolve.hpp agent-notes/T-286.md)
cad_add_test(mesh_cone SOURCES unit/mesh/mesh_cone_test.cpp
             REQUIRES src/cad/mesh/curved_mesh.hpp agent-notes/T-287.md)
cad_add_test(io_step_cone SOURCES unit/io/step_cone_test.cpp
             REQUIRES src/cad/io/step_brep.hpp src/cad/io/step_geometry.hpp agent-notes/T-288.md)
cad_add_test(ops_turned_solid SOURCES unit/ops/turned_solid_test.cpp
             REQUIRES src/cad/ops/turned_solid.hpp agent-notes/T-289.md)
cad_add_test(check_hole_reamed SOURCES unit/check/hole_reamed_test.cpp
             REQUIRES agent-notes/T-290.md)
cad_add_test(model_profile_turn SOURCES unit/model/profile_turn_test.cpp
             REQUIRES src/cad/model/profile_turn.hpp src/cad/ops/turned_solid.hpp agent-notes/T-291.md)
cad_add_test(ops_turned_roles SOURCES unit/ops/turned_roles_test.cpp
             REQUIRES src/cad/ops/turned_roles.hpp src/cad/ops/turned_solid.hpp agent-notes/T-292.md)
cad_add_test(model_build_report_revolve_corner SOURCES unit/model/build_report_revolve_corner_test.cpp
             REQUIRES agent-notes/T-293.md)
cad_add_test(model_run_revolve_turn SOURCES unit/model/run_revolve_turn_test.cpp
             REQUIRES src/cad/model/profile_turn.hpp src/cad/ops/turned_roles.hpp agent-notes/T-294.md)
cad_add_test(ops_recess_cone_disc SOURCES unit/ops/recess_cone_disc_test.cpp
             REQUIRES agent-notes/T-295.md)
cad_add_test(ops_axis_clear SOURCES unit/ops/axis_clear_test.cpp
             REQUIRES src/cad/ops/axis_clear.hpp agent-notes/T-296.md)
cad_add_test(ops_recess_axis SOURCES unit/ops/recess_axis_test.cpp
             REQUIRES src/cad/ops/axis_clear.hpp agent-notes/T-297.md)
cad_add_test(ops_recess_floor SOURCES unit/ops/recess_floor_test.cpp
             REQUIRES agent-notes/T-298.md)
cad_add_test(model_hole_counterbored SOURCES unit/model/hole_counterbored_test.cpp
             REQUIRES agent-notes/T-299.md)
cad_add_test(ops_stepped_hole SOURCES unit/ops/stepped_hole_test.cpp
             REQUIRES src/cad/ops/stepped_hole.hpp agent-notes/T-300.md)
cad_add_test(model_hole_statements SOURCES unit/model/hole_statements_test.cpp
             REQUIRES agent-notes/T-301.md)
cad_add_test(model_run_hole_counterbored SOURCES unit/model/run_hole_counterbored_test.cpp
             REQUIRES src/cad/ops/stepped_hole.hpp agent-notes/T-302.md)
cad_add_test(ops_countersink SOURCES unit/ops/countersink_test.cpp
             REQUIRES src/cad/ops/countersink.hpp agent-notes/T-303.md)
cad_add_test(model_hole_countersunk SOURCES unit/model/hole_countersunk_test.cpp
             REQUIRES agent-notes/T-304.md)
cad_add_test(ops_countersunk_hole SOURCES unit/ops/countersunk_hole_test.cpp
             REQUIRES src/cad/ops/countersunk_hole.hpp agent-notes/T-306.md)
cad_add_test(model_hole_countersink_statements SOURCES unit/model/hole_countersink_statements_test.cpp
             REQUIRES agent-notes/T-305.md)
cad_add_test(check_reach_cone SOURCES unit/check/reach_cone_test.cpp
             REQUIRES agent-notes/T-308.md)
cad_add_test(model_run_hole_countersunk SOURCES unit/model/run_hole_countersunk_test.cpp
             REQUIRES src/cad/ops/countersunk_hole.hpp agent-notes/T-307.md)
cad_add_test(lang_edge_ref SOURCES unit/lang/edge_ref_test.cpp
             REQUIRES agent-notes/T-309.md)
cad_add_test(ops_rim_chamfer SOURCES unit/ops/rim_chamfer_test.cpp
             REQUIRES src/cad/ops/rim_chamfer.hpp agent-notes/T-310.md)
cad_add_test(model_edge_ref SOURCES unit/model/edge_ref_test.cpp
             REQUIRES src/cad/model/edge_ref.hpp agent-notes/T-309.md agent-notes/T-311.md)
cad_add_test(ops_ring_clear SOURCES unit/ops/ring_clear_test.cpp
             REQUIRES src/cad/ops/ring_clear.hpp agent-notes/T-312.md)
cad_add_test(model_run_edge_break SOURCES unit/model/run_edge_break_test.cpp REQUIRES src/cad/model/run_edge_break.hpp src/cad/model/edge_ref.hpp src/cad/ops/rim_chamfer.hpp src/cad/ops/ring_clear.hpp agent-notes/T-313.md)
cad_add_test(model_build_edge_break SOURCES unit/model/build_edge_break_test.cpp REQUIRES src/cad/model/run_edge_break.hpp agent-notes/T-313.md agent-notes/T-314.md)
cad_add_test(model_op_point SOURCES unit/model/op_point_test.cpp REQUIRES src/cad/model/op_point.hpp agent-notes/T-315.md)
cad_add_test(model_run_slot SOURCES unit/model/run_slot_test.cpp REQUIRES src/cad/model/run_slot.hpp src/cad/model/op_point.hpp agent-notes/T-316.md)
cad_add_test(model_build_slot SOURCES unit/model/build_slot_test.cpp REQUIRES src/cad/model/run_slot.hpp agent-notes/T-314.md agent-notes/T-316.md agent-notes/T-317.md)
cad_add_test(check_envelope SOURCES unit/check/envelope_test.cpp REQUIRES src/cad/check/envelope.hpp agent-notes/T-318.md)
cad_add_test(check_rules_envelope SOURCES unit/check/rules_envelope_test.cpp REQUIRES agent-notes/T-319.md)
cad_add_test(cli_check_envelope SOURCES unit/cli/check_envelope_test.cpp REQUIRES src/cad/check/envelope.hpp agent-notes/T-318.md agent-notes/T-319.md agent-notes/T-320.md)
cad_add_test(ops_edge_chamfer SOURCES unit/ops/edge_chamfer_test.cpp REQUIRES src/cad/ops/edge_chamfer.hpp agent-notes/T-321.md)
cad_add_test(ops_wedge_clear SOURCES unit/ops/wedge_clear_test.cpp REQUIRES src/cad/ops/wedge_clear.hpp agent-notes/T-322.md)
cad_add_test(model_edge_break_straight SOURCES unit/model/edge_break_straight_test.cpp REQUIRES src/cad/ops/edge_chamfer.hpp src/cad/ops/wedge_clear.hpp agent-notes/T-321.md agent-notes/T-322.md agent-notes/T-323.md)
cad_add_test(model_asm_uses SOURCES unit/model/asm_uses_test.cpp REQUIRES src/cad/model/asm_uses.hpp agent-notes/T-324.md)
cad_add_test(model_asm_instances SOURCES unit/model/asm_instances_test.cpp REQUIRES src/cad/model/asm_instances.hpp agent-notes/T-325.md)
cad_add_test(model_asm_place SOURCES unit/model/asm_place_test.cpp REQUIRES src/cad/model/asm_place.hpp src/cad/model/asm_instances.hpp agent-notes/T-325.md agent-notes/T-326.md)
cad_add_test(model_asm_bom SOURCES unit/model/asm_bom_test.cpp REQUIRES src/cad/model/asm_bom.hpp agent-notes/T-327.md)
cad_add_test(cli_bom_cmd SOURCES unit/cli/bom_cmd_test.cpp REQUIRES src/cad/cli/bom_cmd.hpp src/cad/model/asm_bom.hpp agent-notes/T-327.md agent-notes/T-328.md)
cad_add_test(model_run_chamfer SOURCES unit/model/run_chamfer_test.cpp REQUIRES agent-notes/T-330.md)
cad_add_test(model_build_chamfer SOURCES unit/model/build_chamfer_test.cpp REQUIRES agent-notes/T-330.md agent-notes/T-331.md)
cad_add_test(model_asm_mates SOURCES unit/model/asm_mates_test.cpp REQUIRES src/cad/model/asm_mates.hpp agent-notes/T-332.md)
cad_add_test(model_asm_fasteners SOURCES unit/model/asm_fasteners_test.cpp REQUIRES src/cad/model/asm_fasteners.hpp agent-notes/T-333.md)
cad_add_test(ops_concentric_faces SOURCES unit/ops/concentric_faces_test.cpp REQUIRES src/cad/ops/concentric_faces.hpp agent-notes/T-334.md)
cad_add_test(cli_bom_fasteners SOURCES unit/cli/bom_fasteners_test.cpp REQUIRES agent-notes/T-335.md)
cad_add_test(ops_coincident_faces SOURCES unit/ops/coincident_faces_test.cpp REQUIRES src/cad/ops/coincident_faces.hpp agent-notes/T-336.md)
cad_add_test(cli_asm_parts SOURCES unit/cli/asm_parts_test.cpp REQUIRES src/cad/cli/asm_parts.hpp agent-notes/T-337.md)
cad_add_test(model_asm_mate_check SOURCES unit/model/asm_mate_check_test.cpp REQUIRES src/cad/model/asm_mate_check.hpp agent-notes/T-338.md)
cad_add_test(cli_asm_mate_report SOURCES unit/cli/asm_mate_report_test.cpp REQUIRES src/cad/cli/asm_mate_report.hpp agent-notes/T-339.md)
cad_add_test(model_asm_placements SOURCES unit/model/asm_placements_test.cpp REQUIRES src/cad/model/asm_placements.hpp agent-notes/T-340.md)
cad_add_test(cli_asm_check SOURCES unit/cli/asm_check_test.cpp REQUIRES src/cad/cli/asm_check.hpp agent-notes/T-341.md)
cad_add_test(cli_asm_part_mass SOURCES unit/cli/asm_part_mass_test.cpp REQUIRES agent-notes/T-342.md)
# `cad check FILE.asm` end to end (T-343): an assembly's mates checked by the program.
if(TARGET cad AND EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-343.md")
  add_test(NAME cli_cad_check_asm
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_check_asm_work"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_check_asm.cmake")
else()
  add_test(NAME cli_cad_check_asm
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_check_asm needs agent-notes/T-343.md"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(cli_cad_check_asm PROPERTIES LABELS pending)
endif()
cad_add_test(cli_bom_mass SOURCES unit/cli/bom_mass_test.cpp REQUIRES src/cad/cli/bom_mass.hpp agent-notes/T-344.md)
cad_add_test(model_asm_mate_impact SOURCES unit/model/asm_mate_impact_test.cpp REQUIRES src/cad/model/asm_mate_impact.hpp agent-notes/T-345.md)
cad_add_test(cli_bom_mass_cmd SOURCES unit/cli/bom_mass_cmd_test.cpp REQUIRES src/cad/cli/bom_mass.hpp agent-notes/T-346.md)
cad_add_test(cli_bom_args SOURCES unit/cli/bom_args_test.cpp REQUIRES src/cad/cli/bom_args.hpp agent-notes/T-347.md)
cad_add_test(cli_path_text SOURCES unit/cli/path_text_test.cpp REQUIRES src/cad/cli/path_text.hpp agent-notes/T-348.md)
cad_add_test(cli_mate_impact SOURCES unit/cli/mate_impact_test.cpp REQUIRES src/cad/cli/mate_impact.hpp src/cad/cli/path_text.hpp agent-notes/T-350.md)
cad_add_test(cli_diff_asm_args SOURCES unit/cli/diff_asm_args_test.cpp REQUIRES agent-notes/T-351.md)
cad_add_test(cli_diff_impact SOURCES unit/cli/diff_impact_test.cpp REQUIRES src/cad/cli/diff_impact.hpp src/cad/cli/mate_impact.hpp agent-notes/T-352.md)
cad_add_test(model_fastener_designation SOURCES unit/model/fastener_designation_test.cpp REQUIRES src/cad/model/fastener_designation.hpp agent-notes/T-354.md)
cad_add_test(model_asm_fastener_check SOURCES unit/model/asm_fastener_check_test.cpp REQUIRES src/cad/model/asm_fastener_check.hpp agent-notes/T-355.md)
cad_add_test(cli_asm_fastener_report SOURCES unit/cli/asm_fastener_report_test.cpp REQUIRES src/cad/cli/asm_fastener_report.hpp src/cad/model/asm_fastener_check.hpp agent-notes/T-356.md)
cad_add_test(cli_asm_check_fasteners SOURCES unit/cli/asm_check_fasteners_test.cpp REQUIRES src/cad/cli/asm_fastener_report.hpp agent-notes/T-357.md)
cad_add_test(ops_place_body SOURCES unit/ops/place_body_test.cpp REQUIRES src/cad/ops/place_body.hpp agent-notes/T-358.md)
cad_add_test(io_step_solids SOURCES unit/io/step_solids_test.cpp REQUIRES src/cad/io/step_solids.hpp agent-notes/T-359.md)
cad_add_test(cli_asm_export SOURCES unit/cli/asm_export_test.cpp REQUIRES src/cad/cli/asm_export.hpp src/cad/io/step_solids.hpp src/cad/ops/place_body.hpp agent-notes/T-360.md)
# `cad export FILE.asm` end to end (T-361): an assembly written as one STEP file.
if(TARGET cad AND EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-361.md")
  add_test(NAME cli_cad_export_asm
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_export_asm_work"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   "-DUSAGE_BOM_MASS=${cad_usage_bom_mass}"
                   "-DUSAGE_RENDER=${cad_usage_render}"
                   "-DUSAGE_RENDER_DIFF=${cad_usage_render_diff}"
                   "-DUSAGE_DIFF_ASM=${cad_usage_diff_asm}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_export_asm.cmake")
else()
  add_test(NAME cli_cad_export_asm
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_export_asm needs agent-notes/T-361.md"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(cli_cad_export_asm PROPERTIES LABELS pending)
endif()
# `cad render --diff OLD FILE` end to end (T-429, D-064).
if(TARGET cad AND EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-429.md")
  add_test(NAME cli_cad_render_diff
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_render_diff_work"
                   "-DEXAMPLE=${PROJECT_SOURCE_DIR}/examples/bracket.part"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_render_diff.cmake")
else()
  add_test(NAME cli_cad_render_diff
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_render_diff needs agent-notes/T-429.md"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(cli_cad_render_diff PROPERTIES LABELS pending)
endif()
# `cad render FILE.asm` end to end (T-417, D-060).
if(TARGET cad AND EXISTS "${PROJECT_SOURCE_DIR}/agent-notes/T-417.md")
  add_test(NAME cli_cad_render_asm
           COMMAND ${CMAKE_COMMAND} "-DEXE=$<TARGET_FILE:cad>"
                   "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_cad_render_asm_work"
                   "-DLAUNCHER=${cad_cli_launcher}"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/check_cad_render_asm.cmake")
else()
  add_test(NAME cli_cad_render_asm
           COMMAND ${CMAKE_COMMAND} "-DMESSAGE=PENDING: cli_cad_render_asm needs agent-notes/T-417.md"
                   -P "${CMAKE_CURRENT_SOURCE_DIR}/policy/pending.cmake")
  set_tests_properties(cli_cad_render_asm PROPERTIES LABELS pending)
endif()
cad_add_test(cli_path_list SOURCES unit/cli/path_list_test.cpp REQUIRES src/cad/cli/path_text.hpp agent-notes/T-362.md)
cad_add_test(ops_edge_fillet SOURCES unit/ops/edge_fillet_test.cpp REQUIRES src/cad/ops/edge_fillet.hpp agent-notes/T-364.md)
cad_add_test(model_run_fillet SOURCES unit/model/run_fillet_test.cpp REQUIRES src/cad/model/run_fillet.hpp src/cad/ops/edge_fillet.hpp agent-notes/T-365.md)
cad_add_test(model_build_fillet SOURCES unit/model/build_fillet_test.cpp REQUIRES src/cad/model/run_fillet.hpp agent-notes/T-366.md)
cad_add_test(cli_check_neutral_ops SOURCES unit/cli/check_neutral_ops_test.cpp REQUIRES agent-notes/T-367.md)
cad_add_test(sketch_constraints SOURCES unit/sketch/constraints_test.cpp REQUIRES src/cad/sketch/constraints.hpp agent-notes/T-368.md)
cad_add_test(sketch_solve SOURCES unit/sketch/solve_test.cpp REQUIRES src/cad/sketch/solve.hpp src/cad/sketch/constraints.hpp agent-notes/T-369.md)
cad_add_test(sketch_dof SOURCES unit/sketch/dof_test.cpp REQUIRES src/cad/sketch/dof.hpp agent-notes/T-370.md)
cad_add_test(model_sketch_points SOURCES unit/model/sketch_points_test.cpp REQUIRES src/cad/model/sketch_points.hpp agent-notes/T-371.md)
cad_add_test(model_sketch_arc_points SOURCES unit/model/sketch_arc_points_test.cpp REQUIRES src/cad/model/sketch_points.hpp agent-notes/T-386.md)
cad_add_test(model_sketch_constraints SOURCES unit/model/sketch_constraints_test.cpp REQUIRES src/cad/model/sketch_constraints.hpp src/cad/model/sketch_points.hpp agent-notes/T-372.md)
cad_add_test(model_sketch_arc_constraints SOURCES unit/model/sketch_arc_constraints_test.cpp REQUIRES src/cad/model/sketch_constraints.hpp src/cad/model/sketch_points.hpp agent-notes/T-384.md agent-notes/T-386.md agent-notes/T-387.md)
cad_add_test(model_sketch_tangent SOURCES unit/model/sketch_tangent_test.cpp REQUIRES src/cad/model/sketch_constraints.hpp src/cad/model/sketch_solved.hpp agent-notes/T-384.md agent-notes/T-386.md agent-notes/T-387.md agent-notes/T-388.md)
cad_add_test(model_sketch_solved SOURCES unit/model/sketch_solved_test.cpp REQUIRES src/cad/model/sketch_solved.hpp src/cad/model/sketch_constraints.hpp src/cad/model/sketch_points.hpp agent-notes/T-373.md)
cad_add_test(model_op_kind_sketch SOURCES unit/model/op_kind_sketch_test.cpp REQUIRES agent-notes/T-374.md)
cad_add_test(model_run_sketch SOURCES unit/model/run_sketch_test.cpp REQUIRES src/cad/model/run_sketch.hpp src/cad/model/sketch_solved.hpp agent-notes/T-374.md agent-notes/T-375.md)
cad_add_test(model_build_sketch SOURCES unit/model/build_sketch_test.cpp REQUIRES src/cad/model/run_sketch.hpp agent-notes/T-375.md agent-notes/T-376.md)
cad_add_test(model_sketch_loop SOURCES unit/model/sketch_loop_test.cpp REQUIRES src/cad/model/sketch_loop.hpp agent-notes/T-377.md)
cad_add_test(model_sketch_loop_arcs SOURCES unit/model/sketch_loop_arcs_test.cpp REQUIRES src/cad/model/sketch_loop.hpp agent-notes/T-386.md agent-notes/T-389.md)
cad_add_test(model_profile_sketch SOURCES unit/model/profile_sketch_test.cpp REQUIRES src/cad/model/profile_sketch.hpp src/cad/model/sketch_loop.hpp agent-notes/T-378.md)
cad_add_test(model_profile_sketch_arc SOURCES unit/model/profile_sketch_arc_test.cpp REQUIRES src/cad/model/profile_sketch.hpp agent-notes/T-386.md agent-notes/T-387.md agent-notes/T-389.md agent-notes/T-390.md)
cad_add_test(model_sketch_outline SOURCES unit/model/sketch_outline_test.cpp REQUIRES src/cad/model/profile_sketch.hpp src/cad/geom/outline_ring.hpp agent-notes/T-388.md agent-notes/T-389.md agent-notes/T-390.md agent-notes/T-393.md agent-notes/T-395.md)
cad_add_test(model_sketch_path SOURCES unit/model/sketch_path_test.cpp REQUIRES src/cad/model/sketch_path.hpp agent-notes/T-404.md)
cad_add_test(model_find_op_sketch SOURCES unit/model/find_op_sketch_test.cpp REQUIRES src/cad/model/profile_sketch.hpp agent-notes/T-405.md)
cad_add_test(model_pattern_along SOURCES unit/model/pattern_along_test.cpp REQUIRES src/cad/model/pattern_along.hpp src/cad/model/sketch_path.hpp src/cad/geom/path_points.hpp agent-notes/T-403.md agent-notes/T-404.md agent-notes/T-405.md agent-notes/T-406.md)
cad_add_test(model_run_hole_along SOURCES unit/model/run_hole_along_test.cpp REQUIRES src/cad/model/pattern_along.hpp src/cad/model/sketch_path.hpp src/cad/geom/path_points.hpp agent-notes/T-403.md agent-notes/T-404.md agent-notes/T-405.md agent-notes/T-406.md agent-notes/T-407.md)
cad_add_test(model_build_sketch_profile SOURCES unit/model/build_sketch_profile_test.cpp REQUIRES src/cad/model/profile_sketch.hpp agent-notes/T-376.md agent-notes/T-378.md agent-notes/T-379.md)
cad_add_test(cli_check_sketch SOURCES unit/cli/check_sketch_test.cpp REQUIRES src/cad/cli/check_sketch.hpp agent-notes/T-380.md)
cad_add_test(cli_check_sketch_cmd SOURCES unit/cli/check_sketch_cmd_test.cpp REQUIRES agent-notes/T-381.md)
cad_add_test(model_build_sketch_contour_revolve SOURCES unit/model/build_sketch_contour_revolve_test.cpp REQUIRES src/cad/model/profile_sketch.hpp agent-notes/T-378.md agent-notes/T-382.md)
cad_add_test(sketch_line_constraints SOURCES unit/sketch/line_constraints_test.cpp REQUIRES agent-notes/T-383.md)
cad_add_test(model_sketch_line_constraints SOURCES unit/model/sketch_line_constraints_reader_test.cpp REQUIRES agent-notes/T-383.md agent-notes/T-384.md)
cad_add_test(model_build_sketch_lines SOURCES unit/model/build_sketch_lines_test.cpp REQUIRES agent-notes/T-379.md agent-notes/T-383.md agent-notes/T-384.md agent-notes/T-385.md)
cad_add_test(model_build_sketch_arcs SOURCES unit/model/build_sketch_arcs_test.cpp REQUIRES src/cad/model/profile_sketch.hpp agent-notes/T-379.md agent-notes/T-385.md agent-notes/T-386.md agent-notes/T-387.md agent-notes/T-388.md agent-notes/T-389.md agent-notes/T-390.md agent-notes/T-391.md)
cad_add_test(model_build_sketch_extrude_arcs SOURCES unit/model/build_sketch_extrude_arcs_test.cpp REQUIRES src/cad/ops/extrude_outline.hpp agent-notes/T-391.md agent-notes/T-394.md agent-notes/T-395.md agent-notes/T-396.md agent-notes/T-398.md)
cad_add_test(model_build_sketch_contour_arcs SOURCES unit/model/build_sketch_contour_arcs_test.cpp REQUIRES src/cad/ops/extrude_outline.hpp agent-notes/T-391.md agent-notes/T-394.md agent-notes/T-395.md agent-notes/T-396.md agent-notes/T-399.md)
cad_add_test(model_build_sketch_pocket_arcs SOURCES unit/model/build_sketch_pocket_arcs_test.cpp REQUIRES src/cad/ops/outline_pocket.hpp agent-notes/T-391.md agent-notes/T-394.md agent-notes/T-395.md agent-notes/T-400.md agent-notes/T-401.md)
cad_add_test(io_step_lex SOURCES unit/io/step_lex_test.cpp
             REQUIRES src/cad/io/step_lex.hpp agent-notes/T-439.md)
cad_add_test(io_step_decode SOURCES unit/io/step_decode_test.cpp
             REQUIRES src/cad/io/step_decode.hpp agent-notes/T-440.md)
cad_add_test(io_step_parse SOURCES unit/io/step_parse_test.cpp
             REQUIRES src/cad/io/step_parse.hpp src/cad/io/step_lex.hpp agent-notes/T-439.md agent-notes/T-441.md)
cad_add_test(io_step_units SOURCES unit/io/step_units_test.cpp
             REQUIRES src/cad/io/step_units.hpp src/cad/io/step_parse.hpp src/cad/io/step_decode.hpp
                      agent-notes/T-440.md agent-notes/T-441.md agent-notes/T-442.md)
cad_add_test(io_step_geom_read SOURCES unit/io/step_geom_read_test.cpp
             REQUIRES src/cad/io/step_geom_read.hpp src/cad/io/step_units.hpp src/cad/io/step_parse.hpp
                      agent-notes/T-441.md agent-notes/T-442.md agent-notes/T-443.md)
cad_add_test(io_step_brep_walk SOURCES unit/io/step_brep_walk_test.cpp
             REQUIRES src/cad/io/step_brep_walk.hpp src/cad/io/step_parse.hpp src/cad/io/step_decode.hpp
                      agent-notes/T-440.md agent-notes/T-441.md agent-notes/T-444.md)
cad_add_test(io_step_brep_read SOURCES unit/io/step_brep_read_test.cpp
             REQUIRES src/cad/io/step_brep_read.hpp src/cad/io/step_brep_walk.hpp src/cad/io/step_geom_read.hpp
                      src/cad/io/step_units.hpp src/cad/io/step_parse.hpp src/cad/io/step_decode.hpp
                      src/cad/io/step_lex.hpp agent-notes/T-439.md agent-notes/T-440.md agent-notes/T-441.md
                      agent-notes/T-442.md agent-notes/T-443.md agent-notes/T-444.md agent-notes/T-445.md)
