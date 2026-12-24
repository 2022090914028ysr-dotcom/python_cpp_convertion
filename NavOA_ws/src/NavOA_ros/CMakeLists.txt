cmake_minimum_required(VERSION 3.5)
project(NavOA_ros)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  std_srvs
  actionlib_msgs
  tf
  tf2_ros
  tf2_geometry_msgs
  rosgraph_msgs
  cartographer_ros_msgs
  dynamic_reconfigure
)

find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   std_msgs
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
generate_dynamic_reconfigure_options(
  cfg/RefSpeed.cfg
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES NavOA_ros
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

## C++ executables (ports of the Python nodes; the launch files now start
## these instead of the .py scripts)
add_executable(vel_filter src/vel_filter.cpp)
add_executable(multi_ultrasonic_scan src/multi_ultrasonic_scan.cpp)
add_executable(path_segment_publisher src/path_segment_publisher.cpp)

add_dependencies(vel_filter ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(multi_ultrasonic_scan ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(path_segment_publisher ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(vel_filter ${catkin_LIBRARIES})
target_link_libraries(multi_ultrasonic_scan ${catkin_LIBRARIES} ${Boost_LIBRARIES} ${CMAKE_THREAD_LIBS_INIT})
target_link_libraries(path_segment_publisher ${catkin_LIBRARIES} ${Boost_LIBRARIES})

## NavOA C++ planner. Sources live in this package. OSQP v1.0.0 is static.
## RKNN Runtime stays dynamic. Baselines are not installed.
## Third-party headers/libs are vendored under <ws>/tools/thirdparty so the
## workspace is self-contained. Every path stays overridable on the cmake line.
set(NAV_THIRDPARTY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/thirdparty")
set(NAV_OSQP_INCLUDE "${NAV_THIRDPARTY_ROOT}/osqp/include/osqp" CACHE PATH "Directory containing osqp.h (OSQP 1.0.0 headers)")
set(NAV_OSQP_STATIC "${NAV_THIRDPARTY_ROOT}/osqp/lib/libosqpstatic.a" CACHE FILEPATH "Path to libosqpstatic.a (OSQP 1.0.0)")

set(RKNN_BACKEND "rknpu3" CACHE STRING "RKNN backend: rknpu2 (RK3588) or rknpu3 (RK3572)")
set_property(CACHE RKNN_BACKEND PROPERTY STRINGS rknpu2 rknpu3)
if(RKNN_BACKEND STREQUAL "rknpu3")
  set(NAV_DUNE_SOURCE src/dune/dune_model_rknn3.cpp)
  set(NAV_RKNN_INCLUDE "${NAV_THIRDPARTY_ROOT}/rknn3/include" CACHE PATH "Directory containing rknn3_api.h")
  set(NAV_RKNN_LIBRARY "${NAV_THIRDPARTY_ROOT}/rknn3/Linux/aarch64/librknn3_api.so" CACHE FILEPATH "Path to librknn3_api.so (RKNN3 runtime)")
  set(NAV_RKNN_HEADER "rknn3_api.h")
elseif(RKNN_BACKEND STREQUAL "rknpu2")
  set(NAV_DUNE_SOURCE src/dune/dune_model.cpp)
  set(NAV_RKNN_INCLUDE "${NAV_THIRDPARTY_ROOT}/rknn" CACHE PATH "Directory containing rknn_api.h")
  set(NAV_RKNN_LIBRARY "/usr/lib/librknnrt.so" CACHE FILEPATH "Path to librknnrt.so (RKNN runtime)")
  set(NAV_RKNN_HEADER "rknn_api.h")
else()
  message(FATAL_ERROR "NavOA_ros: RKNN_BACKEND must be rknpu2 or rknpu3, got '${RKNN_BACKEND}'")
endif()

if(NOT EXISTS "${NAV_OSQP_INCLUDE}/osqp.h")
  message(FATAL_ERROR "NavOA_ros: OSQP headers not found under '${NAV_OSQP_INCLUDE}'. "
                      "Run with -DNAV_OSQP_INCLUDE=<.../include/osqp>")
endif()
if(NOT EXISTS "${NAV_OSQP_STATIC}")
  message(FATAL_ERROR "NavOA_ros: libosqpstatic.a not found at '${NAV_OSQP_STATIC}'. "
                      "Pass -DNAV_OSQP_STATIC=<path-to-libosqpstatic.a>")
endif()
if(NOT EXISTS "${NAV_RKNN_INCLUDE}/${NAV_RKNN_HEADER}")
  message(FATAL_ERROR "NavOA_ros: ${NAV_RKNN_HEADER} not found under '${NAV_RKNN_INCLUDE}'. "
                      "Pass -DNAV_RKNN_INCLUDE=<directory-containing-${NAV_RKNN_HEADER}>")
endif()

add_library(dune_model STATIC ${NAV_DUNE_SOURCE})
add_library(nrmp_solver STATIC src/nrmp/nrmp_solver.cpp)
add_library(pan_solver STATIC src/pan/pan_solver.cpp)
add_library(navoa_planner STATIC src/navoa/navoa_planner.cpp)
add_library(navoa_config STATIC src/navoa_ros/navoa_config.cpp)
add_library(navoa_core STATIC src/navoa_ros/navoa_core.cpp)
add_executable(navoa_node src/navoa_ros/navoa_node.cpp)

set_target_properties(
  dune_model nrmp_solver pan_solver navoa_planner navoa_config navoa_core navoa_node
  PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
             SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)

target_include_directories(dune_model PUBLIC src/dune PRIVATE ${NAV_RKNN_INCLUDE})
target_include_directories(nrmp_solver PUBLIC src/nrmp PRIVATE ${NAV_OSQP_INCLUDE})
target_include_directories(pan_solver PUBLIC src/pan src/dune src/nrmp)
target_include_directories(navoa_planner PUBLIC src/navoa src/pan src/dune src/nrmp)
target_include_directories(navoa_config PUBLIC src/navoa_ros)
target_include_directories(navoa_core PUBLIC src/navoa_ros)
target_include_directories(navoa_node PRIVATE src/navoa_ros src/navoa ${catkin_INCLUDE_DIRS})

target_link_libraries(dune_model PUBLIC ${NAV_RKNN_LIBRARY})
target_link_libraries(nrmp_solver PUBLIC ${NAV_OSQP_STATIC} m)
target_link_libraries(pan_solver PUBLIC dune_model nrmp_solver)
target_link_libraries(navoa_planner PUBLIC pan_solver)
target_link_libraries(navoa_node
  navoa_core
  navoa_config
  navoa_planner
  pan_solver
  dune_model
  nrmp_solver
  ${NAV_OSQP_STATIC}
  ${NAV_RKNN_LIBRARY}
  m
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES})
add_dependencies(navoa_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## IMU mux. Selection matches scripts/imu_mux.py. The logic test is not installed.
add_executable(imu_mux src/imu_mux.cpp)
add_executable(imu_mux_logic_test src/imu_mux.cpp)
target_compile_definitions(imu_mux_logic_test PRIVATE IMU_MUX_LOGIC_TEST)
set_target_properties(imu_mux PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(imu_mux PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(imu_mux ${catkin_LIBRARIES})
add_dependencies(imu_mux ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Motor serial node. Finite commands match scripts/velocity_subscriber.py.
## Protocol and PTY tests are not installed.
add_library(motor_protocol STATIC
  src/motor/motor_protocol.cpp
  src/motor/serial_port.cpp
  src/motor/motor_session.cpp)
set_target_properties(motor_protocol PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(motor_protocol PUBLIC src/motor)

add_executable(motor_protocol_test src/motor/motor_protocol_test.cpp)
add_executable(motor_pty_test src/motor/motor_pty_test.cpp)
add_executable(velocity_subscriber src/velocity_subscriber.cpp)
set_target_properties(motor_protocol_test motor_pty_test velocity_subscriber PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_link_libraries(motor_protocol_test motor_protocol pthread)
target_link_libraries(motor_pty_test motor_protocol util pthread)
target_include_directories(velocity_subscriber PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(velocity_subscriber motor_protocol ${catkin_LIBRARIES} pthread)
add_dependencies(velocity_subscriber ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## WIT IMU publisher. Finite frames match scripts/imu_publisher.py.
## Protocol and PTY tests are not installed.
add_library(imu_protocol STATIC
  src/imu/imu_protocol.cpp
  src/imu/imu_device.cpp)
set_target_properties(imu_protocol PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(imu_protocol PUBLIC src/imu)

add_executable(imu_protocol_test src/imu/imu_protocol_test.cpp)
add_executable(imu_pty_test src/imu/imu_pty_test.cpp)
add_executable(imu_publisher src/imu_publisher.cpp)
set_target_properties(imu_protocol_test imu_pty_test imu_publisher PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_link_libraries(imu_protocol_test imu_protocol pthread)
target_link_libraries(imu_pty_test imu_protocol util pthread)
target_include_directories(imu_publisher PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(imu_publisher imu_protocol ${catkin_LIBRARIES} pthread)
add_dependencies(imu_publisher ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Three small nodes. Production launch files still start the Python scripts.
add_executable(vel_filter_debug_monitor src/vel_filter_debug_monitor.cpp)
add_executable(data_logger src/data_logger.cpp)
add_executable(voice_goal_router src/voice_goal_router.cpp)
set_target_properties(vel_filter_debug_monitor data_logger voice_goal_router PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(vel_filter_debug_monitor PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(data_logger PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(voice_goal_router PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(vel_filter_debug_monitor ${catkin_LIBRARIES})
target_link_libraries(data_logger ${catkin_LIBRARIES})
target_link_libraries(voice_goal_router ${catkin_LIBRARIES})
add_dependencies(vel_filter_debug_monitor ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(data_logger ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(voice_goal_router ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Goal and manual command tools. Production launch files still start the Python scripts.
add_executable(goal_publisher_node src/goal_publisher_node.cpp)
add_executable(send_forward_goal src/send_forward_goal.cpp)
set_target_properties(goal_publisher_node send_forward_goal PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(goal_publisher_node PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(send_forward_goal PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(goal_publisher_node ${catkin_LIBRARIES})
target_link_libraries(send_forward_goal ${catkin_LIBRARIES})
add_dependencies(goal_publisher_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(send_forward_goal ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Serial and teleop bridges. Production launch files still start the Python scripts.
add_executable(teleop_bridge src/teleop_bridge.cpp)
add_executable(serial_cmd_vel_imu_bridge src/serial_cmd_vel_imu_bridge.cpp)
set_target_properties(teleop_bridge serial_cmd_vel_imu_bridge PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(teleop_bridge PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(serial_cmd_vel_imu_bridge PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(teleop_bridge ${catkin_LIBRARIES})
target_link_libraries(serial_cmd_vel_imu_bridge ${catkin_LIBRARIES})
add_dependencies(teleop_bridge ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(serial_cmd_vel_imu_bridge ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Localization recovery. Production launch files still start the Python script.
add_executable(localization_recovery src/localization_recovery.cpp)
set_target_properties(localization_recovery PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(localization_recovery PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(localization_recovery ${catkin_LIBRARIES})
add_dependencies(localization_recovery ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Legacy helper nodes. Production launch files are unchanged.
add_executable(map_control src/map_control_node.cpp)
add_executable(map_odom_freezer src/map_odom_freezer_node.cpp)
add_executable(align_leg_origin src/align_leg_origin_node.cpp)
set_target_properties(map_control map_odom_freezer align_leg_origin PROPERTIES
  CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  SKIP_BUILD_RPATH TRUE INSTALL_RPATH "" INSTALL_RPATH_USE_LINK_PATH FALSE)
target_include_directories(map_control PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(map_odom_freezer PRIVATE ${catkin_INCLUDE_DIRS})
target_include_directories(align_leg_origin PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(map_control ${catkin_LIBRARIES})
target_link_libraries(map_odom_freezer ${catkin_LIBRARIES})
target_link_libraries(align_leg_origin ${catkin_LIBRARIES})
add_dependencies(map_control ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(map_odom_freezer ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(align_leg_origin ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/NavOA_ros.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
# add_executable(${PROJECT_NAME}_node src/NavOA_ros_node.cpp)

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Python node scripts were removed after the C++ migration; only the C++
## executables below are installed.

## Install C++ executables
install(TARGETS vel_filter multi_ultrasonic_scan path_segment_publisher navoa_node imu_mux velocity_subscriber imu_publisher
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS vel_filter_debug_monitor data_logger voice_goal_router
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS goal_publisher_node send_forward_goal
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS teleop_bridge serial_cmd_vel_imu_bridge
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS localization_recovery
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS map_control map_odom_freezer align_leg_origin
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Share files the navigation launch resolves through $(find NavOA_ros).
install(FILES launch/navoa_nav_only.launch launch/bot_runner.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
install(FILES example/gazebo_limo/launch/NavOA_gazebo_limo.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/example/gazebo_limo/launch)
install(FILES
  example/gazebo_limo/config/NavOA_planner_limo.yaml
  example/gazebo_limo/config/costmap_common_params.yaml
  example/gazebo_limo/config/local_costmap_params.yaml
  example/gazebo_limo/config/global_costmap_params.yaml
  example/gazebo_limo/config/depth_obstacle_layers.yaml
  example/gazebo_limo/config/global_planner_params.yaml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/example/gazebo_limo/config)
install(FILES
  example/gazebo_limo/pretrain_limo/model_5000_quant.rknn
  example/gazebo_limo/pretrain_limo/model_5000.pth
  example/gazebo_limo/pretrain_limo/model_5000_obs_point_net_rk3572_v104_fp16.rknn
  example/gazebo_limo/pretrain_limo/model_5000_obs_point_net_rk3572_v104_fp16.weight
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/example/gazebo_limo/pretrain_limo)
install(FILES example/gazebo_limo/rviz/robit_map.rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/example/gazebo_limo/rviz)
install(FILES param/base_local_planner_params.yaml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/param)

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_NavOA_ros.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
