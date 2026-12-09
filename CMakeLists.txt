cmake_minimum_required(VERSION 3.16)
project(discrete_pid_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_library(pid STATIC src/pid_controller.cpp)
target_include_directories(pid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
    target_compile_options(pid PRIVATE /W4)
else()
    target_compile_options(pid PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()

add_executable(pid_tests tests/test_pid_controller.cpp)
target_link_libraries(pid_tests PRIVATE pid)
add_test(NAME pid_unit_tests COMMAND pid_tests)

add_executable(pid_sim
    src/main.cpp
    src/thermal_plant.cpp
    src/metrics.cpp
    src/csv_writer.cpp
    src/simulator.cpp
)
target_link_libraries(pid_sim PRIVATE pid)
