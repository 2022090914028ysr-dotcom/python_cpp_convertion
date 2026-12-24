cmake_minimum_required(VERSION 3.16)
project(navoa_ros_node LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(NAV_SRC "/userdata/app/Robit_SlamNav/NavOA_ws/src/NavOA_ros/src")

add_library(navoa_config STATIC navoa_config.cpp)
target_include_directories(navoa_config PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_library(navoa_core STATIC navoa_core.cpp)
target_include_directories(navoa_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(navoa_core_test navoa_core_test.cpp)
target_link_libraries(navoa_core_test PRIVATE navoa_core navoa_config)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  dynamic_reconfigure
)

set(RECFG_ROOT ${CMAKE_BINARY_DIR}/dynamic_reconfigure)
set(RECFG_HEADER ${RECFG_ROOT}/include/NavOA_ros/RefSpeedConfig.h)
add_custom_command(
  OUTPUT ${RECFG_HEADER}
  COMMAND /bin/bash -c "source /opt/ros/noetic/setup.bash && /usr/bin/python3 /userdata/app/Robit_SlamNav/NavOA_ws/src/NavOA_ros/cfg/RefSpeed.cfg /opt/ros/noetic/share/dynamic_reconfigure ${RECFG_ROOT}/share ${RECFG_ROOT}/include/NavOA_ros ${RECFG_ROOT}/python"
  DEPENDS /userdata/app/Robit_SlamNav/NavOA_ws/src/NavOA_ros/cfg/RefSpeed.cfg
          /opt/ros/noetic/share/dynamic_reconfigure/templates/ConfigType.h.template
  COMMENT "Generating RefSpeedConfig.h"
  VERBATIM
)
add_custom_target(navoa_refspeed_gencfg DEPENDS ${RECFG_HEADER})

add_executable(navoa_node
  navoa_node.cpp
  ${NAV_SRC}/navoa/navoa_planner.cpp
  ${NAV_SRC}/pan/pan_solver.cpp
)
target_include_directories(navoa_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${RECFG_ROOT}/include
  ${NAV_SRC}/navoa
  ${NAV_SRC}/pan
  ${NAV_SRC}/dune
  ${NAV_SRC}/nrmp
  ${catkin_INCLUDE_DIRS}
)
add_dependencies(navoa_node navoa_refspeed_gencfg)
target_link_libraries(navoa_node PRIVATE
  navoa_core
  navoa_config
  ${catkin_LIBRARIES}
  /userdata/dune_build/libdune_model.a
  /userdata/nrmp_build/libnrmp_solver.a
  /home/ubuntu/Robit_SlamNav_python_cpp/third_party/osqp-install/lib/libosqpstatic.a
  /usr/lib/librknnrt.so
  m
)
