cmake_minimum_required(VERSION 3.20)

project(RobotPickupPlanner
    VERSION 0.1.0
    DESCRIPTION "Data Structures Course Project - Problem 6: Optimal Robot Pickup Path Planning"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Force UTF-8 source/execution charset when supported by GCC/Clang/MSVC.
if(MSVC)
    add_compile_options(/utf-8)
else()
    add_compile_options(-finput-charset=UTF-8 -fexec-charset=UTF-8)
endif()

option(ROBOT_BUILD_GUI "Build the SFML 3 + Dear ImGui desktop application" ON)
option(ROBOT_BUILD_TESTS "Build doctest unit tests" ON)

# ---------------------------------------------------------------------------
# Core Algorithm Library (zero GUI dependency)
# ---------------------------------------------------------------------------
add_library(robot_core STATIC
    src/core/problem.cpp
    src/core/resources.cpp
    src/core/solver_types.cpp
    src/core/exact_solver.cpp
    src/core/bitmask_dp.cpp
    src/core/heuristic.cpp
    src/core/metaheuristic.cpp
    src/core/benchmark.cpp
    src/core/comparisons.cpp
    src/core/convergence.cpp
)
target_include_directories(robot_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
if(NOT MSVC)
    target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------------------
# CLI Executable
# ---------------------------------------------------------------------------
add_executable(robot_cli
    src/cli/main.cpp
)
target_link_libraries(robot_cli
    PRIVATE
        robot_core
)
if(NOT MSVC)
    target_compile_options(robot_cli PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------------------
# GUI Executable (SFML 3.0.2 + Dear ImGui v1.91.9b + ImGui-SFML v3.0)
# ---------------------------------------------------------------------------
if(ROBOT_BUILD_GUI)
    find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)
    find_package(OpenGL REQUIRED)

    add_library(imgui_sfml_local STATIC
        third_party/imgui/imgui.cpp
        third_party/imgui/imgui_draw.cpp
        third_party/imgui/imgui_tables.cpp
        third_party/imgui/imgui_widgets.cpp
        third_party/imgui-sfml/imgui-SFML.cpp
    )
    target_include_directories(imgui_sfml_local
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui"
            "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui-sfml"
    )
    target_compile_definitions(imgui_sfml_local
        PUBLIC
            IMGUI_USER_CONFIG="imconfig-SFML.h"
            IMGUI_SFML_STATIC
    )
    target_link_libraries(imgui_sfml_local
        PUBLIC
            SFML::Graphics
            SFML::Window
            SFML::System
            OpenGL::GL
    )

    add_executable(robot_gui
        src/gui/main.cpp
        src/gui/app.cpp
        src/gui/renderer.cpp
    )
    target_link_libraries(robot_gui
        PRIVATE
            robot_core
            imgui_sfml_local
    )
    if(NOT MSVC)
        target_compile_options(robot_gui PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

# ---------------------------------------------------------------------------
# Unit Tests (doctest)
# ---------------------------------------------------------------------------
if(ROBOT_BUILD_TESTS)
    enable_testing()
    add_executable(robot_tests
        tests/test_problem.cpp
        tests/test_solvers.cpp
        tests/test_metaheuristic.cpp
        tests/test_benchmark.cpp
    )
    target_include_directories(robot_tests
        PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/third_party/doctest"
    )
    target_compile_definitions(robot_tests
        PRIVATE
            ROBOT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    target_link_libraries(robot_tests
        PRIVATE
            robot_core
    )
    if(NOT MSVC)
        target_compile_options(robot_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME unit_tests COMMAND robot_tests)
    add_test(NAME cli_convergence
        COMMAND ${CMAKE_COMMAND}
            "-DCLI=$<TARGET_FILE:robot_cli>"
            "-DINPUT=${CMAKE_CURRENT_SOURCE_DIR}/data/small_n10/sample_demo.csv"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_convergence.cmake"
    )
endif()

# ---------------------------------------------------------------------------
# Self-contained dist/ staging target (executables + runtime DLLs + data)
# ---------------------------------------------------------------------------
set(ROBOT_DIST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/dist" CACHE PATH "Output directory for self-contained bundle")
set(ROBOT_DIST_DEPS robot_cli)
if(ROBOT_BUILD_GUI)
    list(APPEND ROBOT_DIST_DEPS robot_gui)
endif()

add_custom_target(package_dist
    COMMAND ${CMAKE_COMMAND}
        "-DDIST_DIR=${ROBOT_DIST_DIR}"
        "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
        "-DCLI_EXE=$<TARGET_FILE:robot_cli>"
        "-DGUI_EXE=$<$<BOOL:${ROBOT_BUILD_GUI}>:$<TARGET_FILE:robot_gui>>"
        "-DCXX_COMPILER=${CMAKE_CXX_COMPILER}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stage_dist.cmake"
    DEPENDS ${ROBOT_DIST_DEPS}
    COMMENT "Staging self-contained runtime bundle into ${ROBOT_DIST_DIR}"
    VERBATIM
)
