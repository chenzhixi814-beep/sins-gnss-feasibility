cmake_minimum_required(VERSION 3.16)
project(sins_driver LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_executable(sins_driver
    sins_driver.cpp
    navi_algorithm.cpp
    SafeFunction.cpp)
target_include_directories(sins_driver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
if(MSVC)
  target_compile_options(sins_driver PRIVATE /W4)
else()
  target_compile_options(sins_driver PRIVATE -Wall -Wextra -Wpedantic -Wno-unused-parameter)
  target_link_libraries(sins_driver PRIVATE m)
endif()
