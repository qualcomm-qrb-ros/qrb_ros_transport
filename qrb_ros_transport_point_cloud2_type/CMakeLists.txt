cmake_minimum_required(VERSION 3.20)
project(qrb_ros_transport_point_cloud2_type)

# Default to C17
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 17)
  set(CMAKE_C_STANDARD_REQUIRED ON)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/point_cloud2.cpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # Match the repository's clang-format workflow instead of conflicting defaults.
  set(ament_cmake_uncrustify_FOUND TRUE)
  find_package(ament_cmake_test REQUIRED)
  find_program(CLANG_FORMAT_EXECUTABLE NAMES clang-format REQUIRED)
  file(GLOB_RECURSE format_sources
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/examples/*.cpp")
  ament_add_test(clang_format
    COMMAND "${CLANG_FORMAT_EXECUTABLE}" --dry-run --Werror --style=file ${format_sources}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
