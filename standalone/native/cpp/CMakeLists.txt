cmake_minimum_required(VERSION 3.18)
project(parkour_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Keep IEEE results as written (no FMA contraction or fast-math), so a solve and the expected-output fixtures do not
# depend on what the optimizer chooses to fuse.
# A switch over a kind without a case for a new one doesn't build: that is how each rule about kinds of moves hears of it.
add_compile_options(-ffp-contract=off -fno-fast-math -Wall -Wextra -Werror=switch)
# Trap mode needs no sanitizer runtime; any undefined behavior aborts the process.
option(PKC_SANITIZE "Build with the undefined-behavior sanitizer in trap mode" OFF)
if(PKC_SANITIZE)
  add_compile_options(-fsanitize=undefined -fsanitize-trap=undefined)
endif()

add_library(pkc_core STATIC src/canonical.cpp src/coefficients.cpp src/envelopes.cpp src/gate.cpp src/program.cpp src/screen.cpp src/sha256.cpp src/vertical.cpp
            src/constraints/avoidance.cpp src/constraints/contacts.cpp src/constraints/encounters.cpp src/constraints/hit_events.cpp src/constraints/variants.cpp src/reachability/screen.cpp
            src/heuristics/backward.cpp src/heuristics/held_ticks.cpp src/heuristics/sides.cpp src/heuristics/stepping.cpp src/movement/contact_combinations.cpp src/movement/contact_profiles.cpp src/movement/contacts.cpp src/movement/cases.cpp src/movement/generation.cpp src/movement/generation_anywhere.cpp src/movement/normal.cpp src/reachability/service.cpp src/search/anchors/adapter.cpp src/search/anchors/policy.cpp src/search/backward/limits.cpp src/search/backward/list.cpp src/search/backward/list_repair.cpp src/search/backward/low_walls.cpp src/search/backward/moves.cpp src/search/backward/place_map.cpp src/search/backward/report.cpp src/search/backward/search.cpp src/search/backward/stopped_ticks.cpp src/search/backward/wall_hits.cpp src/search/bounds/remaining.cpp src/search/comparison.cpp src/search/dfs.cpp src/search/dfs_search.cpp src/search/dfs_state.cpp src/search/engine.cpp src/search/feasibility.cpp src/search/frontier.cpp src/search/goals.cpp src/search/identity.cpp src/search/node.cpp src/search/ordered_route.cpp src/search/repair.cpp src/search/reserves.cpp src/movement/ladder/ceiling.cpp src/movement/ladder/choices.cpp src/movement/ladder/episodes.cpp src/movement/ladder/transfers.cpp src/movement/ladder/events.cpp src/movement/ladder/schedules.cpp src/movement/ladder/settings.cpp src/movement/settings.cpp src/movement/transfer_outline.cpp src/movement/transfer_table.cpp src/movement/transfer_targets.cpp src/movement/transfer_variants.cpp src/movement/travel.cpp src/movement/unit_generation.cpp src/movement/units.cpp src/movement/vertical_profiles.cpp src/movement/whole_moves.cpp src/observability/turns.cpp src/io/capture.cpp src/io/checkpoint_store.cpp src/io/search_checkpoint.cpp src/io/search_records.cpp src/io/store.cpp src/search/application.cpp src/work.cpp
            src/numerics/builders.cpp src/numerics/constraints.cpp src/numerics/disk.cpp src/numerics/full_strength_proof.cpp src/numerics/post_alarm.cpp src/numerics/result.cpp src/numerics/continuation.cpp src/numerics/model.cpp src/numerics/solver.cpp src/numerics/tick_solver.cpp
            src/scene/geometry.cpp src/scene/ladders.cpp src/scene/normalize.cpp src/scene/objectives.cpp src/scene/route.cpp src/scene/scene.cpp src/scene/static_collision.cpp
            src/spatial/cells.cpp src/spatial/reach.cpp src/spatial/regions.cpp src/spatial/surfaces.cpp
            src/validation/numerical.cpp src/validation/vertical.cpp
            src/frame/guide_points.cpp src/frame/held_strats.cpp src/frame/moves.cpp src/frame/natural_jump.cpp src/frame/sweep.cpp)
target_include_directories(pkc_core PUBLIC include)

# Clarabel.cpp's C API over the Rust solver, at 0.11.1. Only its Rust wrapper is built (its C++ API needs Eigen);
# third_party/clarabel/Cargo.lock pins the crates. Needs cargo.
include(FetchContent)
FetchContent_Declare(clarabel_cpp GIT_REPOSITORY https://github.com/oxfordcontrol/Clarabel.cpp.git
                     GIT_TAG 0de6259a3edfd5cc041ec42b2148599ce63e73cb  # v0.11.1
                     GIT_SUBMODULES Clarabel.rs SOURCE_SUBDIR no-cmake-build)
FetchContent_MakeAvailable(clarabel_cpp)
find_program(CARGO cargo HINTS "$ENV{HOME}/.cargo/bin" REQUIRED)
set(CLARABEL_TARGET_DIR "${CMAKE_BINARY_DIR}/clarabel-target")
set(CLARABEL_LIBRARY "${CLARABEL_TARGET_DIR}/release/libclarabel_c.a")
add_custom_command(OUTPUT "${CLARABEL_LIBRARY}"
  COMMAND "${CMAKE_COMMAND}" -E copy "${CMAKE_CURRENT_SOURCE_DIR}/third_party/clarabel/Cargo.lock"
          "${clarabel_cpp_SOURCE_DIR}/rust_wrapper/Cargo.lock"
  COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${CLARABEL_TARGET_DIR}"
          "${CARGO}" build --release --locked --lib --manifest-path "${clarabel_cpp_SOURCE_DIR}/rust_wrapper/Cargo.toml"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/clarabel/Cargo.lock" VERBATIM)
add_custom_target(clarabel_build DEPENDS "${CLARABEL_LIBRARY}")
add_library(clarabel_c STATIC IMPORTED)
set_target_properties(clarabel_c PROPERTIES IMPORTED_LOCATION "${CLARABEL_LIBRARY}"
                      INTERFACE_INCLUDE_DIRECTORIES "${clarabel_cpp_SOURCE_DIR}/include")
add_dependencies(clarabel_c clarabel_build)
target_link_libraries(pkc_core PUBLIC clarabel_c)
# The checkpoint store (io/store.hpp) keeps its objects zlib-compressed in a SQLite database.
find_package(SQLite3 REQUIRED)
find_package(ZLIB REQUIRED)
target_link_libraries(pkc_core PUBLIC SQLite::SQLite3 ZLIB::ZLIB)

# The solve entry: search/application.hpp's solve_case as an executable.
add_executable(pkc_solve src/tools/solve.cpp)
target_link_libraries(pkc_solve PRIVATE pkc_core)
# One numerical request, solved by the IPOPT worker.
add_executable(pkc_ipopt src/tools/ipopt.cpp)
target_link_libraries(pkc_ipopt PRIVATE pkc_core)
# A saved report as JSON.
add_executable(pkc_report src/tools/report.cpp)
target_link_libraries(pkc_report PRIVATE pkc_core)

# The IPOPT worker links casadi with its IPOPT plugin. PKC_CASADI_ROOT names a casadi directory (the one holding
# cmake/casadi-config.cmake); unset on macOS arm64, CMake fetches the pinned casadi 3.8.1 release. Its CMake
# config expects the libraries in a directory named casadi.
set(PKC_CASADI_ROOT "" CACHE PATH "A casadi directory with cmake/casadi-config.cmake")
set(casadi_directory "${PKC_CASADI_ROOT}")
if(NOT casadi_directory AND APPLE AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")
  FetchContent_Declare(casadi
    URL https://github.com/casadi/casadi/releases/download/3.8.1/casadi-3.8.1-osx-arm64-matlab2018b.zip
    URL_HASH SHA256=f8eb5b111e10466d385bbb696328133949ea347e7d33f20d70879cce9177e549
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_DIR "${FETCHCONTENT_BASE_DIR}/casadi-root/casadi" SOURCE_SUBDIR no-cmake-build)
  FetchContent_MakeAvailable(casadi)
  set(casadi_directory "${casadi_SOURCE_DIR}")
endif()
if(casadi_directory)
  # A plain variable, so a casadi_DIR cached by an earlier configure never wins over the directory chosen above.
  set(casadi_DIR "${casadi_directory}/cmake")
  find_package(casadi CONFIG REQUIRED PATHS "${casadi_directory}/cmake" NO_DEFAULT_PATH)
  # The worker's code is a library apart from its main, so the tests (tests/numerics/worker_test.cpp) link it too.
  add_library(pkc_numerics_worker_core STATIC src/numerics/worker.cpp)
  target_link_libraries(pkc_numerics_worker_core PUBLIC pkc_core casadi::casadi)
  add_executable(pkc_numerics_worker src/numerics/worker_main.cpp)
  target_link_libraries(pkc_numerics_worker PRIVATE pkc_numerics_worker_core)
  set_target_properties(pkc_numerics_worker PROPERTIES BUILD_RPATH "${casadi_directory}")
else()
  message(WARNING "No PKC_CASADI_ROOT: pkc_numerics_worker is not built, so IPOPT solves cannot run")
endif()

# The solver tests (tests/): GoogleTest, fetched like Clarabel.cpp; `ctest` runs them. Last, so they see every target.
option(PKC_BUILD_TESTS "Build the solver tests" ON)
if(PKC_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
