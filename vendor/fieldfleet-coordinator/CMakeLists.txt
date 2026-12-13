cmake_minimum_required(VERSION 3.21)
project(FieldFleetCoordinator LANGUAGES CXX)

option(FIELDFLEET_COORDINATOR_BUILD_TESTS "Build FieldFleet coordinator tests" ${PROJECT_IS_TOP_LEVEL})
option(FIELDFLEET_COORDINATOR_BUILD_EXAMPLE "Build the FieldFleet coordinator example" ${PROJECT_IS_TOP_LEVEL})

add_library(fieldfleet_coordinator STATIC src/coordinator.cpp)
add_library(fieldfleet::coordinator ALIAS fieldfleet_coordinator)
target_compile_features(fieldfleet_coordinator PUBLIC cxx_std_17)
target_include_directories(fieldfleet_coordinator PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
set_target_properties(fieldfleet_coordinator PROPERTIES
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON)

if(FIELDFLEET_COORDINATOR_BUILD_EXAMPLE)
    add_executable(fieldfleet_coordinator_example examples/survey.cpp)
    target_link_libraries(fieldfleet_coordinator_example PRIVATE fieldfleet::coordinator)
endif()

if(FIELDFLEET_COORDINATOR_BUILD_TESTS)
    enable_testing()
    add_executable(fieldfleet_coordinator_tests tests/coordinator_tests.cpp)
    target_link_libraries(fieldfleet_coordinator_tests PRIVATE fieldfleet::coordinator)

    foreach(suite IN ITEMS grid failures separation invalid_input)
        add_test(NAME fieldfleet_coordinator_${suite}
                 COMMAND fieldfleet_coordinator_tests ${suite})
    endforeach()
    if(TARGET fieldfleet_coordinator_example)
        add_test(NAME fieldfleet_coordinator_example COMMAND fieldfleet_coordinator_example)
    endif()
endif()
