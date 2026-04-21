# Standalone host-side tests for the pure-C++ pieces of the firmware.
# Build + run with:
#   cmake -S test -B test/build
#   cmake --build test/build
#   ctest --test-dir test/build --output-on-failure

cmake_minimum_required(VERSION 3.16)
project(lodestar_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

add_executable(attitude_test
    attitude_test.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../main/fusion/attitude.cpp
)
target_include_directories(attitude_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../main
)
target_compile_options(attitude_test PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion
)

add_test(NAME attitude_test COMMAND attitude_test)
