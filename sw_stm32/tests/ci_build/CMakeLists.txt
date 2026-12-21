# Host test: scripts/ci_build.py, the warning limit of the CI build
# (--max-warnings). Feeds it compiler and linker output.
#
#   cmake -S sw_stm32/tests/ci_build -B build/ci_build_test
#   ctest --test-dir build/ci_build_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(ci_build_test NONE)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

enable_testing()
add_test(NAME ci_build_warnings
  COMMAND ${Python3_EXECUTABLE} -m unittest -v test_ci_build
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
set_tests_properties(ci_build_warnings PROPERTIES
  ENVIRONMENT "SW_STM32_SCRIPTS=${SW_STM32}/scripts;PYTHONDONTWRITEBYTECODE=1")
