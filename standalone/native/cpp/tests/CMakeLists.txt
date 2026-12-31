FetchContent_Declare(googletest GIT_REPOSITORY https://github.com/google/googletest.git
                     GIT_TAG b514bdc898e2951020cbdca1304b75f5950d1f59)  # v1.15.2
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# What the tests share, for the programs below and for probes (tools/probe.py).
add_library(pkc_test_support STATIC support/backward_checks.cpp support/compiler.cpp support/generation.cpp support/ladder.cpp support/movement.cpp support/numerics.cpp support/process.cpp support/random.cpp support/random_courses.cpp support/random_player.cpp support/repair.cpp support/search.cpp support/spatial.cpp support/values.cpp support/variants.cpp)
target_include_directories(pkc_test_support PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/src")
target_compile_definitions(pkc_test_support PUBLIC PKC_TEST_FIXTURES="${PROJECT_SOURCE_DIR}/../../tests/fixtures")
target_link_libraries(pkc_test_support PUBLIC pkc_core GTest::gtest)
# Every *_test.cpp below this directory joins the one test binary, so a new test file needs no edit here.
file(GLOB_RECURSE PKC_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*_test.cpp")
add_executable(pkc_tests ${PKC_TEST_SOURCES})
target_link_libraries(pkc_tests PRIVATE pkc_test_support GTest::gtest_main)
# The backward search on more courses than the suite has time for (docs/TESTING.md).
add_executable(pkc_backward_courses tools/backward_courses.cpp)
target_compile_definitions(pkc_backward_courses PRIVATE PKC_CASES="${PROJECT_SOURCE_DIR}/../../cases")
target_link_libraries(pkc_backward_courses PRIVATE pkc_test_support)
# The executables the tools/ tests run; their numerical solves need the IPOPT worker beside them.
target_compile_definitions(pkc_tests PRIVATE PKC_SOLVE_BINARY="$<TARGET_FILE:pkc_solve>" PKC_IPOPT_BINARY="$<TARGET_FILE:pkc_ipopt>"
                                            PKC_REPORT_BINARY="$<TARGET_FILE:pkc_report>")
add_dependencies(pkc_tests pkc_solve pkc_ipopt pkc_report)
if(TARGET pkc_numerics_worker)
  target_compile_definitions(pkc_tests PRIVATE PKC_NUMERICS_WORKER)
  add_dependencies(pkc_tests pkc_numerics_worker)
  target_link_libraries(pkc_tests PRIVATE pkc_numerics_worker_core)
  set_target_properties(pkc_tests PROPERTIES BUILD_RPATH "${casadi_directory}")
endif()
include(GoogleTest)
gtest_discover_tests(pkc_tests DISCOVERY_MODE PRE_TEST)
