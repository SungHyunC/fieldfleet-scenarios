cmake_minimum_required(VERSION 3.21)
project(fieldfleet_scenarios LANGUAGES CXX)

option(FIELDFLEET_WITH_ROS "Build the ROS 2 node and launch tests" ON)
set(FIELDFLEET_SIBLING_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/vendor" CACHE PATH
    "Directory containing the five FieldFleet source trees")
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

foreach(component IN ITEMS sim planner behavior coordinator)
    add_subdirectory("${FIELDFLEET_SIBLING_ROOT}/fieldfleet-${component}" "upstream/${component}")
endforeach()

add_library(fieldfleet_survey_core STATIC src/scenario.cpp src/survey.cpp)
target_include_directories(fieldfleet_survey_core PUBLIC include)
target_compile_features(fieldfleet_survey_core PUBLIC cxx_std_17)
target_compile_options(fieldfleet_survey_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)
target_link_libraries(fieldfleet_survey_core
    PUBLIC nlohmann_json::nlohmann_json
    PRIVATE yaml-cpp fieldfleet::sim fieldfleet::planner fieldfleet::behavior fieldfleet::coordinator)

if(FIELDFLEET_WITH_ROS)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(rosbag2_cpp REQUIRED)
    find_package(std_msgs REQUIRED)

    add_executable(fieldfleet_survey src/survey_node.cpp)
    target_link_libraries(fieldfleet_survey fieldfleet_survey_core)
    ament_target_dependencies(fieldfleet_survey rclcpp rosbag2_cpp std_msgs)

    install(TARGETS fieldfleet_survey DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY launch scenarios DESTINATION share/${PROJECT_NAME})

    if(BUILD_TESTING)
        find_package(launch_testing_ament_cmake REQUIRED)
        foreach(scenario IN ITEMS baseline crash blocked proximity tick_limit)
            add_launch_test(test/test_survey_launch.py TARGET "survey_${scenario}" TIMEOUT 60
                APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test" ARGS "scenario:=${scenario}")
        endforeach()
    endif()

    ament_package()
endif()
