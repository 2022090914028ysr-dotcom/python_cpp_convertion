cmake_minimum_required(VERSION 3.0.2)
project(tof_ros)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  std_msgs
  sensor_msgs
)

add_message_files(
  FILES
  TofChannel.msg
  TofSample.msg
  TofGroup.msg
  TofScan.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS message_runtime roscpp std_msgs sensor_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Pure wire-protocol codec (no ROS deps) — reusable and unit-testable.
add_library(tof_protocol src/protocol.cpp)
target_include_directories(tof_protocol PUBLIC include)

# M1: protocol parity test against the Python codec (host_monitor.py).
add_executable(test_protocol test/test_protocol.cpp)
target_link_libraries(test_protocol tof_protocol)

# M2: boost::asio serial group driver (no ROS deps) + group-assembly test.
find_package(Boost REQUIRED COMPONENTS system)
add_library(tof_group_driver src/group_driver.cpp)
target_include_directories(tof_group_driver PUBLIC include)
target_link_libraries(tof_group_driver tof_protocol ${Boost_LIBRARIES}
                      ${CMAKE_THREAD_LIBS_INIT})

add_executable(test_group test/test_group.cpp)
target_link_libraries(test_group tof_protocol tof_group_driver
                      ${Boost_LIBRARIES} ${CMAKE_THREAD_LIBS_INIT})

# M3: RK3572 M8001 character-device scan reader (no ROS deps).
add_library(tof_m8001_driver src/m8001_driver.cpp)
target_include_directories(tof_m8001_driver PUBLIC include)

add_executable(test_m8001 test/test_m8001.cpp)
target_link_libraries(test_m8001 tof_m8001_driver)

# Legacy boost::asio serial stream driver, retained for the MCU protocol tools.
add_library(tof_stream_driver src/stream_driver.cpp)
target_include_directories(tof_stream_driver PUBLIC include)
target_link_libraries(tof_stream_driver tof_protocol ${Boost_LIBRARIES}
                      ${CMAKE_THREAD_LIBS_INIT})

# ROS driver node — reads /dev/robit-m8001 and publishes scan diagnostics plus
# the existing per-channel and distance topics.
add_executable(tof_driver_node src/tof_driver_node.cpp)
add_dependencies(tof_driver_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(tof_driver_node tof_m8001_driver ${catkin_LIBRARIES})

install(TARGETS tof_protocol tof_group_driver tof_stream_driver
                tof_m8001_driver tof_driver_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
