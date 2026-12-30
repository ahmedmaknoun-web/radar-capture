cmake_minimum_required(VERSION 3.16)
project(radar_capture_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(radar_tracker src/tracker.cpp src/jamming.cpp)
target_include_directories(radar_tracker PUBLIC include)
if(NOT MSVC)
  target_compile_options(radar_tracker PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(radar_core_cli src/main.cpp)
target_link_libraries(radar_core_cli PRIVATE radar_tracker)

enable_testing()
add_executable(radar_tracker_tests tests/test_tracker.cpp)
target_link_libraries(radar_tracker_tests PRIVATE radar_tracker)
add_test(NAME radar_tracker_tests COMMAND radar_tracker_tests)

add_executable(radar_jamming_tests tests/test_jamming.cpp)
target_link_libraries(radar_jamming_tests PRIVATE radar_tracker)
if(NOT MSVC)
  target_compile_options(radar_jamming_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME radar_jamming_tests COMMAND radar_jamming_tests)

add_executable(radar_benchmark benchmarks/benchmark.cpp)
target_link_libraries(radar_benchmark PRIVATE radar_tracker)
