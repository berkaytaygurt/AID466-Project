cmake_minimum_required(VERSION 3.8)
project(following_study)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(xacro REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
add_library(hospital_actor_plugin SHARED src/hospital_actor_plugin.cpp)
target_compile_features(hospital_actor_plugin PUBLIC cxx_std_17)
target_include_directories(hospital_actor_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(hospital_actor_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(hospital_actor_plugin gazebo_ros rclcpp nav_msgs geometry_msgs std_srvs)
add_library(pedestrian_plugin SHARED src/pedestrian_plugin.cpp)
target_compile_features(pedestrian_plugin PUBLIC cxx_std_17)
target_include_directories(pedestrian_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(pedestrian_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(pedestrian_plugin gazebo_ros rclcpp nav_msgs)
add_library(lidar_body_plugin SHARED src/lidar_body_plugin.cpp)
target_compile_features(lidar_body_plugin PUBLIC cxx_std_17)
target_include_directories(lidar_body_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(lidar_body_plugin ${GAZEBO_LIBRARIES})
add_library(attach_plugin SHARED src/attach_plugin.cpp)
target_compile_features(attach_plugin PUBLIC cxx_std_17)
target_include_directories(attach_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(attach_plugin ${GAZEBO_LIBRARIES})
install(TARGETS hospital_actor_plugin pedestrian_plugin lidar_body_plugin attach_plugin LIBRARY DESTINATION lib)
install(PROGRAMS following_study/hospital_follower.py DESTINATION lib/${PROJECT_NAME})

# Python paketi kur
ament_python_install_package(${PROJECT_NAME})

# Python yürütülebilir dosyaları (node'lar)
install(PROGRAMS
  following_study/follower_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME follower_node
)

# Python scriptleri
install(PROGRAMS
  scripts/capture_stills.py
  scripts/record_clip.py
  scripts/evaluate_system.py
  scripts/verify_hospital_tracking.py
  scripts/evaluate_story_runs.py
  scripts/lidar_view.py
  scripts/record_lidar.py
  DESTINATION lib/${PROJECT_NAME}
)

# URDF dosyasını xacro'dan üret
find_program(XACRO_EXEC xacro)
if(XACRO_EXEC)
  set(URDF_OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/robot.urdf)
  add_custom_command(
    OUTPUT ${URDF_OUTPUT}
    COMMAND ${XACRO_EXEC} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/robot.urdf.xacro -o ${URDF_OUTPUT}
    DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/urdf/robot.urdf.xacro
    COMMENT "xacro -> URDF dönüştürülüyor"
  )
  add_custom_target(generate_urdf ALL DEPENDS ${URDF_OUTPUT})
  install(FILES ${URDF_OUTPUT} DESTINATION share/${PROJECT_NAME}/urdf)
endif()

# Statik dosyalar
install(DIRECTORY
  worlds
  models
  launch
  config
  scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
