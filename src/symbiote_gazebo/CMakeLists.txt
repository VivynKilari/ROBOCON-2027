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

# Gazebo plugins that move the robot
foreach(plugin grip_assist holonomic_drive smooth_joint)
  add_library(${plugin} MODULE src/${plugin}.cpp)
  target_link_libraries(${plugin} gz-plugin::register gz-sim::gz-sim)
  install(TARGETS ${plugin} LIBRARY DESTINATION lib/${PROJECT_NAME})
endforeach()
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
  foreach(test test_drive test_match test_skills)
    ament_add_pytest_test(${test} test/${test}.py TIMEOUT 600
      APPEND_ENV GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:holonomic_drive>)
  endforeach()
endif()

ament_package()
