cmake_minimum_required(VERSION 3.16)
project(qcldpc CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
add_compile_options(-Wall -Wextra)
# Optional target ISA, e.g. -DQCLDPC_MARCH=x86-64-v3 (AVX2) or native.
set(QCLDPC_MARCH "" CACHE STRING "value for -march (empty = compiler default)")
if(QCLDPC_MARCH)
  add_compile_options(-march=${QCLDPC_MARCH})
endif()

find_package(Threads REQUIRED)

add_library(qcldpc_core
  src/code.cpp
  src/encoder.cpp
  src/decoder.cpp
  src/channel.cpp
  src/schedule.cpp
  src/vectors.cpp
  src/fpga.cpp
  src/floor.cpp)
target_include_directories(qcldpc_core PUBLIC include)

add_executable(qcldpc src/main.cpp)
target_link_libraries(qcldpc PRIVATE qcldpc_core Threads::Threads)

enable_testing()
add_executable(qcldpc_tests tests/test_qcldpc.cpp)
target_link_libraries(qcldpc_tests PRIVATE qcldpc_core)
add_test(NAME qcldpc_tests COMMAND qcldpc_tests)
