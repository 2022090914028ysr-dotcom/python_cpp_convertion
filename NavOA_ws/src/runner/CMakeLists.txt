cmake_minimum_required(VERSION 3.5)
project(runner)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  rospy
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  actionlib_msgs
  tf2_ros
  cartographer_ros_msgs
)

catkin_package()

# status_state decisions live in a ROS-free library. The test is not installed.
add_library(status_logic STATIC src/status_logic.cpp)
set_target_properties(status_logic PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(status_logic PUBLIC src)

add_executable(status_logic_test src/status_logic_test.cpp)
set_target_properties(status_logic_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_link_libraries(status_logic_test status_logic)

add_executable(status_state_node src/status_state_node.cpp)
set_target_properties(status_state_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE
  INSTALL_RPATH ""
  INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(status_state_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(status_state_node status_logic ${catkin_LIBRARIES})
add_dependencies(status_state_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS status_state_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Lidar angular upsampling node (C++ port of script/lidar_upsample.py).
add_executable(lidar_upsample src/lidar_upsample.cpp)
set_target_properties(lidar_upsample PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE
  INSTALL_RPATH ""
  INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(lidar_upsample PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(lidar_upsample ${catkin_LIBRARIES})
add_dependencies(lidar_upsample ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS lidar_upsample
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Publishes an empty nav_msgs/Path to /move_base/GlobalPlanner/plan when a
# move_base goal goes terminal, clearing the stale path from RViz/the app.
add_executable(plan_clearer src/plan_clearer.cpp)
set_target_properties(plan_clearer PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE
  INSTALL_RPATH ""
  INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(plan_clearer PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(plan_clearer ${catkin_LIBRARIES})
add_dependencies(plan_clearer ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS plan_clearer
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# runner_manager decisions are ROS-free. pkill stays a recorded hook.
# The supervisor is the only fork/exec path, and it signals only its own session.
add_library(exploration_supervisor STATIC src/exploration_supervisor.cpp)
set_target_properties(exploration_supervisor PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(exploration_supervisor PUBLIC src)

add_executable(exploration_supervisor_test src/exploration_supervisor_test.cpp)
set_target_properties(exploration_supervisor_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_link_libraries(exploration_supervisor_test exploration_supervisor)

add_library(runner_logic STATIC src/runner_logic.cpp)
set_target_properties(runner_logic PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(runner_logic PUBLIC src)
target_link_libraries(runner_logic PUBLIC m)

add_executable(runner_logic_test src/runner_logic_test.cpp)
set_target_properties(runner_logic_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_link_libraries(runner_logic_test runner_logic)

add_executable(runner_manager src/runner_manager_node.cpp)
set_target_properties(runner_manager PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE
  INSTALL_RPATH ""
  INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(runner_manager PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(runner_manager exploration_supervisor runner_logic ${catkin_LIBRARIES})
add_dependencies(runner_manager ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS runner_manager
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Python scripts are not installed in the C++ release: they are superseded by
# C++ nodes (status_state_node, runner_manager, lidar_upsample) or are no
# longer launched by the runtime bringup.
# catkin_install_python(PROGRAMS
#   script/runner_node.py
#   script/mode_manager.py
#   script/status_state.py
#   script/leg_odom_footprint_broadcaster.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  USE_SOURCE_PERMISSIONS
)

# The package has no param directory. Installing a missing directory fails the release build.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/param")
  install(DIRECTORY param/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/param
    USE_SOURCE_PERMISSIONS
  )
endif()

# Install shell scripts
install(PROGRAMS
  script/run.sh
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/script
)
