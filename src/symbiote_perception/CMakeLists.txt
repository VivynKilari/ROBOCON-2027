cmake_minimum_required(VERSION 3.20)
project(symbiote_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/make_dataset DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # No copyright notices and no C++ yet.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  foreach(test test_dataset test_make_dataset)
    ament_add_pytest_test(${test} test/${test}.py TIMEOUT 600)
  endforeach()
endif()

ament_package()
