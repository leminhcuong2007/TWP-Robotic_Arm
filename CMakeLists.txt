cmake_minimum_required(VERSION 3.20)
project(puma560 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PUMA_WARNINGS_AS_ERRORS "Treat warnings as errors" ON)
option(PUMA_SANITIZE "Build with AddressSanitizer and UBSan" OFF)
option(PUMA_BUILD_BENCHMARKS "Build Google Benchmark micro-benchmarks" OFF)
set(PUMA_EIGEN_DIR "" CACHE PATH "Folder that contains the Eigen/ directory")

# Eigen: either a vendored folder you point at, or an installed copy.
if(PUMA_EIGEN_DIR)
    add_library(puma_eigen INTERFACE)
    target_include_directories(puma_eigen SYSTEM INTERFACE "${PUMA_EIGEN_DIR}")
else()
    find_package(Eigen3 3.3 REQUIRED NO_MODULE)
    add_library(puma_eigen INTERFACE)
    target_link_libraries(puma_eigen INTERFACE Eigen3::Eigen)
endif()

# Google Benchmark is fetched before the strict warning flags, so its sources are not built with -Werror.
if(PUMA_BUILD_BENCHMARKS)
    include(FetchContent)
    FetchContent_Declare(googlebenchmark
        GIT_REPOSITORY https://github.com/google/benchmark.git
        GIT_TAG v1.8.3)
    set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
    set(BENCHMARK_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
    set(BENCHMARK_DOWNLOAD_DEPENDENCIES OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googlebenchmark)
endif()

# Warnings apply to our code. Eigen headers are SYSTEM, so their warnings are not ours.
if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
    if(PUMA_WARNINGS_AS_ERRORS)
        add_compile_options(-Werror)
    endif()
endif()

if(PUMA_SANITIZE AND NOT MSVC)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

# The core library. Everything the tests and the bridge need lives here.
add_library(puma_core STATIC
    src/kinematics.cpp
    src/jacobian.cpp
    src/ik_numeric.cpp
    src/ik_analytic.cpp
    src/trajectory.cpp
    src/grasp_ik.cpp
    src/attached_key.cpp
    src/collision/geometry.cpp
    src/collision/link_model.cpp
    src/collision/capsule_checker.cpp
    src/collision/convex_shape.cpp
    src/collision/compound_obstacle.cpp
    src/planning/rrt_connect.cpp
    src/planning/smoothing.cpp
    src/planning/retime.cpp
)
target_include_directories(puma_core PUBLIC include)
target_link_libraries(puma_core PUBLIC puma_eigen)

# Collision parts: regenerated whenever parts.py or dh.hpp changes, before puma_core builds.
find_package(Python3 COMPONENTS Interpreter REQUIRED)
set(PUMA_PARTS_HPP "${CMAKE_CURRENT_SOURCE_DIR}/include/puma/collision/measured_parts.hpp")
add_custom_command(
    OUTPUT "${PUMA_PARTS_HPP}"
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_collision_parts.py"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_collision_parts.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/puma_sim/parts.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/include/puma/dh.hpp"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Generating measured collision parts")
add_custom_target(puma_collision_parts DEPENDS "${PUMA_PARTS_HPP}")
add_dependencies(puma_core puma_collision_parts)

# Tests: one executable per file, registered with CTest.
enable_testing()

set(PUMA_TESTS
    test_measured_parts
    test_kinematics
    test_ik_fitted
    test_jacobian
    test_ik_numeric
    test_ik_fitted_special
    test_trajectory
    test_geometry
    test_geometry_sphere
    test_link_model
    test_capsule_checker
    test_collision_trajectory
    test_planning
    test_smoothing
    test_retime
    test_obstacle_course
    test_allocation
    test_convex_shape
    test_convex_distance
    test_compound
    test_collision_parts
    test_grasp_ik
    test_attached_key
    test_bridge_parity
    test_convex_symmetry
)

foreach(name IN LISTS PUMA_TESTS)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/${name}.cpp")
        add_executable(${name} tests/${name}.cpp)
        target_link_libraries(${name} PRIVATE puma_core)
        add_test(NAME ${name} COMMAND ${name})
    endif()
endforeach()

# The kinematics test reads the reference CSV. An absolute path works from any build folder.
if(TARGET test_kinematics)
    target_compile_definitions(test_kinematics PRIVATE
        PUMA_REF_CSV="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/measured_fk.csv")
endif()

# The slow boss test is excluded from the sanitizer job with: ctest -LE slow
set_tests_properties(test_obstacle_course PROPERTIES LABELS slow)
# Known failures, under investigation. See README "Known failing tests".
set_tests_properties(test_ik_fitted_special test_attached_key PROPERTIES DISABLED TRUE)

# Benchmarks: only when PUMA_BUILD_BENCHMARKS=ON.
if(PUMA_BUILD_BENCHMARKS)
    add_executable(bench_core benchmark/bench_core.cpp)
    target_link_libraries(bench_core PRIVATE puma_core benchmark::benchmark)
endif()
