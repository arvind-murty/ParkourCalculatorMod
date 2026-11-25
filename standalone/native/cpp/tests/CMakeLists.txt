FetchContent_Declare(googletest GIT_REPOSITORY https://github.com/google/googletest.git
                     GIT_TAG b514bdc898e2951020cbdca1304b75f5950d1f59)  # v1.15.2
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Every *_test.cpp below this directory joins the one test binary, so a new test file needs no edit here.
file(GLOB_RECURSE PKC_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*_test.cpp")
add_executable(pkc_tests ${PKC_TEST_SOURCES} support/values.cpp)
target_include_directories(pkc_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/src")
target_compile_definitions(pkc_tests PRIVATE PKC_TEST_FIXTURES="${PROJECT_SOURCE_DIR}/../../tests/fixtures"
                                            PKC_TEST_GOLDEN="${PROJECT_SOURCE_DIR}/../../tests/golden")
target_link_libraries(pkc_tests PRIVATE pkc_core GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(pkc_tests DISCOVERY_MODE PRE_TEST)
