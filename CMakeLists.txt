cmake_minimum_required(VERSION 3.5)
project(mysimrobot)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/color_detector_node.py
  scripts/goal_sender_node.py
  scripts/obstacle_wait_node.py
  scripts/text_command_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/command_interpreter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
