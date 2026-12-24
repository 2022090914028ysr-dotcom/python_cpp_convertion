cmake_minimum_required(VERSION 3.5)
project(nav_maps)

find_package(catkin REQUIRED)
catkin_package()

# Ship every map asset into share/nav_maps/maps.
install(DIRECTORY maps/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/maps
  USE_SOURCE_PERMISSIONS
)

# Ship the save/list helpers.
install(DIRECTORY scripts/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
  USE_SOURCE_PERMISSIONS
)
