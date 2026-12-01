cmake_minimum_required(VERSION 3.16)
project(so_arm_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(so_arm_grasp_plugin SHARED src/grasp_plugin.cpp)
target_compile_features(so_arm_grasp_plugin PUBLIC cxx_std_17)
target_compile_options(so_arm_grasp_plugin PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(so_arm_grasp_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(so_arm_grasp_plugin PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(so_arm_grasp_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(so_arm_grasp_plugin gazebo_ros rclcpp std_srvs)

add_library(so101_mirror_plugin SHARED src/so101_mirror_plugin.cpp)
target_compile_features(so101_mirror_plugin PUBLIC cxx_std_17)
target_compile_options(so101_mirror_plugin PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(so101_mirror_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(so101_mirror_plugin PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(so101_mirror_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(so101_mirror_plugin gazebo_msgs gazebo_ros geometry_msgs rclcpp sensor_msgs std_msgs)

ament_python_install_package(${PROJECT_NAME})
install(TARGETS so_arm_grasp_plugin so101_mirror_plugin LIBRARY DESTINATION lib)
install(PROGRAMS scripts/pick_and_place scripts/fk_learning scripts/fk_dashboard
  scripts/so101_source scripts/so101_viser scripts/import_aoe_scene
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch meshes urdf worlds DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

set(SO101_DESCRIPTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/description/so101"
  CACHE PATH "Directory containing the SO-101 URDFs and assets")
if(EXISTS "${SO101_DESCRIPTION_DIR}/so101_new_calib.urdf"
   AND EXISTS "${SO101_DESCRIPTION_DIR}/so101_leader_new_calib.urdf"
   AND IS_DIRECTORY "${SO101_DESCRIPTION_DIR}/assets")
  install(FILES
    "${SO101_DESCRIPTION_DIR}/so101_new_calib.urdf"
    "${SO101_DESCRIPTION_DIR}/so101_leader_new_calib.urdf"
    DESTINATION share/${PROJECT_NAME}/so101)
  install(DIRECTORY "${SO101_DESCRIPTION_DIR}/assets"
    DESTINATION share/${PROJECT_NAME}/so101 FILES_MATCHING PATTERN "*.stl")
  install(FILES "${SO101_DESCRIPTION_DIR}/LICENSE" "${SO101_DESCRIPTION_DIR}/README.md"
    DESTINATION share/${PROJECT_NAME}/so101 OPTIONAL)
else()
  message(WARNING "SO-101 models unavailable. Set SO101_DESCRIPTION_DIR to a directory with both URDFs and their assets.")
endif()

get_filename_component(so101_scenes "${CMAKE_CURRENT_SOURCE_DIR}/../../scenes" ABSOLUTE)
if(IS_DIRECTORY "${so101_scenes}")
  # Local launches also see scenes added to the workspace after this build.
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/so101_scenes_path" "${so101_scenes}\n")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/so101_scenes_path" DESTINATION share/${PROJECT_NAME})
  install(DIRECTORY "${so101_scenes}" DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(kinematics test/test_kinematics.py)
  ament_add_pytest_test(fk_learning test/test_fk_learning.py)
  ament_add_pytest_test(so101_scene test/test_so101_scene.py)
endif()

ament_package()
