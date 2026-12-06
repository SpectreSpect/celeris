cmake_minimum_required(VERSION 3.20)

project(celeris_dynamics_contract_tests LANGUAGES CXX)

enable_testing()

add_executable(trajectory_contract_tests trajectory_contract_tests.cpp)
target_compile_features(trajectory_contract_tests PRIVATE cxx_std_20)
set_target_properties(trajectory_contract_tests PROPERTIES CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(trajectory_contract_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_test(NAME trajectory_contract COMMAND trajectory_contract_tests)

add_executable(component_contract_tests component_contract_tests.cpp)
target_compile_features(component_contract_tests PRIVATE cxx_std_20)
set_target_properties(component_contract_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(component_contract_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME component_contracts COMMAND component_contract_tests)

add_executable(forward_trajectory_evaluator_tests forward_trajectory_evaluator_tests.cpp)
target_compile_features(forward_trajectory_evaluator_tests PRIVATE cxx_std_20)
set_target_properties(forward_trajectory_evaluator_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(forward_trajectory_evaluator_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME forward_trajectory_evaluator COMMAND forward_trajectory_evaluator_tests)

add_executable(fixed_grid_anchor_rule_tests fixed_grid_anchor_rule_tests.cpp)
target_compile_features(fixed_grid_anchor_rule_tests PRIVATE cxx_std_20)
set_target_properties(fixed_grid_anchor_rule_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(fixed_grid_anchor_rule_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME fixed_grid_anchor_rule COMMAND fixed_grid_anchor_rule_tests)

add_executable(multi_anchor_evaluator_tests multi_anchor_evaluator_tests.cpp)
target_compile_features(multi_anchor_evaluator_tests PRIVATE cxx_std_20)
set_target_properties(multi_anchor_evaluator_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(multi_anchor_evaluator_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME multi_anchor_evaluator COMMAND multi_anchor_evaluator_tests)

add_executable(state_derivative_evaluator_tests state_derivative_evaluator_tests.cpp)
target_compile_features(state_derivative_evaluator_tests PRIVATE cxx_std_20)
set_target_properties(state_derivative_evaluator_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(state_derivative_evaluator_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME state_derivative_evaluator COMMAND state_derivative_evaluator_tests)

add_executable(numerical_integration_method_tests numerical_integration_method_tests.cpp)
target_compile_features(numerical_integration_method_tests PRIVATE cxx_std_20)
set_target_properties(numerical_integration_method_tests PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(numerical_integration_method_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME numerical_integration_method COMMAND numerical_integration_method_tests)

set_tests_properties(
    trajectory_contract component_contracts forward_trajectory_evaluator fixed_grid_anchor_rule
    multi_anchor_evaluator state_derivative_evaluator numerical_integration_method
    PROPERTIES TIMEOUT 30
)
