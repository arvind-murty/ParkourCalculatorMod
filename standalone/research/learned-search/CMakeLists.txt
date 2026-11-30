cmake_minimum_required(VERSION 3.18)
project(learned_search LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The native core's own project, so pkc_core builds with its exact flags; only the targets linked here build.
set(PKC_NATIVE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../native/cpp")
set(PKC_BUILD_TESTS OFF CACHE BOOL "The native suite runs from its own build tree" FORCE)
add_subdirectory("${PKC_NATIVE_DIR}" pkc_native EXCLUDE_FROM_ALL)
add_compile_options(-ffp-contract=off -fno-fast-math -Wall -Wextra)

add_library(learned_search STATIC make_case.cpp ip_generator.cpp auto_anchors.cpp solver_run.cpp launchpad_generator.cpp genome.cpp guide_points.cpp)
target_include_directories(learned_search PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${PKC_NATIVE_DIR}/src")
target_link_libraries(learned_search PUBLIC pkc_core)

add_executable(ip_generate ip_generate.cpp)
target_link_libraries(ip_generate PRIVATE learned_search)
add_executable(launchpad_generate launchpad_generate.cpp)
target_link_libraries(launchpad_generate PRIVATE learned_search)
add_executable(archive_run archive_run.cpp)
target_link_libraries(archive_run PRIVATE learned_search)
add_executable(auto_anchors auto_anchors_main.cpp)
target_link_libraries(auto_anchors PRIVATE learned_search)
add_executable(guide_points guide_points_main.cpp)
target_link_libraries(guide_points PRIVATE learned_search)
add_executable(frame_facts frame_facts.cpp)
target_link_libraries(frame_facts PRIVATE learned_search)
# The probe solves through the native build's IPOPT worker, as pkc_solve does.
target_compile_definitions(frame_facts PRIVATE PKC_NUMERICS_WORKER="${PKC_NATIVE_DIR}/../../build/native/cpp/pkc_numerics_worker")

enable_testing()
add_executable(make_case_test make_case_test.cpp)
target_link_libraries(make_case_test PRIVATE learned_search)
target_compile_definitions(make_case_test PRIVATE PKC_STANDALONE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_test(NAME make_case COMMAND make_case_test)

add_executable(ip_generator_test ip_generator_test.cpp)
target_link_libraries(ip_generator_test PRIVATE learned_search)
add_test(NAME ip_generator COMMAND ip_generator_test)

add_executable(auto_anchors_test auto_anchors_test.cpp)
target_link_libraries(auto_anchors_test PRIVATE learned_search)
add_test(NAME auto_anchors COMMAND auto_anchors_test)

add_executable(guide_points_test guide_points_test.cpp)
target_link_libraries(guide_points_test PRIVATE learned_search)
add_test(NAME guide_points COMMAND guide_points_test)

add_executable(launchpad_generator_test launchpad_generator_test.cpp)
target_link_libraries(launchpad_generator_test PRIVATE learned_search)
add_test(NAME launchpad_generator COMMAND launchpad_generator_test)

add_executable(genome_test genome_test.cpp)
target_link_libraries(genome_test PRIVATE learned_search)
target_compile_definitions(genome_test PRIVATE LS_TESTDATA="${CMAKE_CURRENT_SOURCE_DIR}/testdata")
add_test(NAME genome COMMAND genome_test)
