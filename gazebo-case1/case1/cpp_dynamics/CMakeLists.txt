cmake_minimum_required(VERSION 3.16)
project(case1_dynamics_check LANGUAGES CXX)

enable_testing()
find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_executable(case1_rollout_check dynamics.cpp rollout_check.cpp)
target_compile_features(case1_rollout_check PRIVATE cxx_std_17)

add_test(NAME case1_wrap_rollout
  COMMAND "${Python3_EXECUTABLE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/verify_wrap.py"
          "$<TARGET_FILE:case1_rollout_check>")
set_tests_properties(case1_wrap_rollout PROPERTIES ENVIRONMENT "PYTHONIOENCODING=utf-8")
