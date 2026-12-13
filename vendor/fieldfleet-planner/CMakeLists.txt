cmake_minimum_required(VERSION 3.16)
project(fieldfleet_planner VERSION 0.1.0 LANGUAGES CXX)

set(fieldfleet_planner_standalone OFF)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(fieldfleet_planner_standalone ON)
endif()

option(FIELDFLEET_PLANNER_BUILD_TESTS "Build fieldfleet planner tests" ${fieldfleet_planner_standalone})
option(FIELDFLEET_PLANNER_BUILD_EXAMPLES "Build fieldfleet planner examples" ${fieldfleet_planner_standalone})

add_library(fieldfleet_planner STATIC src/planner.cpp)
add_library(fieldfleet::planner ALIAS fieldfleet_planner)
target_include_directories(fieldfleet_planner PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(fieldfleet_planner PUBLIC cxx_std_17)
set_target_properties(fieldfleet_planner PROPERTIES
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
)

if(FIELDFLEET_PLANNER_BUILD_EXAMPLES)
    add_executable(fieldfleet_planner_example examples/route.cpp)
    target_link_libraries(fieldfleet_planner_example PRIVATE fieldfleet::planner)
endif()

if(FIELDFLEET_PLANNER_BUILD_TESTS)
    enable_testing()
    add_executable(fieldfleet_planner_tests tests/planner_tests.cpp)
    target_link_libraries(fieldfleet_planner_tests PRIVATE fieldfleet::planner)
    foreach(case IN ITEMS geometry validation routing clearance corners optimality)
        add_test(NAME fieldfleet_planner.${case} COMMAND fieldfleet_planner_tests ${case})
    endforeach()
endif()
