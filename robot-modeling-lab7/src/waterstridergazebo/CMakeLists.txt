cmake_minimum_required(VERSION 3.8)
project(waterstridergazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(uuv_gazebo_ros_plugins_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

install(DIRECTORY launch meshes robots urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*~"
  EXCLUDE)

add_executable(thrusters_controller_node src/thrusters_controller_node.cpp)

ament_target_dependencies(thrusters_controller_node
  rclcpp
  rcl_interfaces
  std_msgs
  geometry_msgs
  uuv_gazebo_ros_plugins_msgs)
target_link_libraries(thrusters_controller_node Eigen3::Eigen)

install(TARGETS thrusters_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*~"
  EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  set(DESCRIPTIONS_PYTHON_TESTS
      test/test_urdf_files.py
  )

  foreach(T ${DESCRIPTIONS_PYTHON_TESTS})
    get_filename_component(_test_name ${T} NAME_WE)
    ament_add_pytest_test(${_test_name} ${T}
      PYTHON_EXECUTABLE "${PYTHON_EXECUTABLE}"
      APPEND_ENV AMENT_PREFIX_PATH=${ament_index_build_path}
      PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
      TIMEOUT 120
    )
  endforeach()
endif()

ament_package()
