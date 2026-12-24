cmake_minimum_required(VERSION 3.5)
project(marl_mapping)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  actionlib_msgs
  nav_msgs
  sensor_msgs
  tf
  tf2_ros
  visualization_msgs
  cv_bridge
)

find_package(OpenCV REQUIRED)
if(NOT OpenCV_VERSION VERSION_EQUAL "4.2.0")
  message(FATAL_ERROR "frontier_core requires OpenCV 4.2.0, found ${OpenCV_VERSION}")
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES frontier_core exploration_logic
)

# Python package is not installed in the C++ release: the exploration node
# has a C++ implementation (exploration_node below) and the Python stack is
# not part of the runtime bringup.
# catkin_python_setup()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_library(frontier_core STATIC src/frontier_core.cpp)
set_target_properties(frontier_core PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(frontier_core PUBLIC include)
target_link_libraries(frontier_core PUBLIC ${OpenCV_LIBS})

add_executable(frontier_core_test src/frontier_core_test.cpp)
set_target_properties(frontier_core_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_link_libraries(frontier_core_test frontier_core)

add_library(exploration_logic STATIC src/exploration_logic.cpp)
set_target_properties(exploration_logic PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON)
target_compile_options(exploration_logic PRIVATE -Wall -Wextra -Werror)
target_include_directories(exploration_logic PUBLIC include)
target_link_libraries(exploration_logic PUBLIC frontier_core)

add_executable(exploration_logic_test src/exploration_logic_test.cpp)
set_target_properties(exploration_logic_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_compile_options(exploration_logic_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(exploration_logic_test exploration_logic)

add_executable(exploration_node src/exploration_node.cpp)
set_target_properties(exploration_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON)
target_compile_options(exploration_node PRIVATE -Wall -Wextra -Werror)
target_link_libraries(exploration_node exploration_logic ${catkin_LIBRARIES})

install(TARGETS frontier_core exploration_logic
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(TARGETS exploration_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(FILES include/marl_mapping/frontier_core.hpp
              include/marl_mapping/exploration_logic.hpp
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

# Inactive Python exploration scripts/package are not installed in the C++
# release; the C++ exploration_node executable is built instead.
# catkin_install_python(PROGRAMS
#   scripts/exploration_node.py
#   scripts/robot_interface.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# install(DIRECTORY src/marl_mapping
#   DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
# )

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# Install config files
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
