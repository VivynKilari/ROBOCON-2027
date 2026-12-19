cmake_minimum_required(VERSION 3.20)
project(symbiote_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)

# Gazebo plugin that drives the robot
add_library(holonomic_drive MODULE src/holonomic_drive.cpp)
target_link_libraries(holonomic_drive gz-plugin::register gz-sim::gz-sim)
install(TARGETS holonomic_drive LIBRARY DESTINATION lib/${PROJECT_NAME})
ament_environment_hooks(hooks/gz_plugins.dsv.in)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch rviz worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_drive test/test_drive.py TIMEOUT 180
    APPEND_ENV GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:holonomic_drive>)
endif()

ament_package()
