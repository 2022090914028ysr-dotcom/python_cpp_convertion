cmake_minimum_required(VERSION 3.16)
project(navoa_pan LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(NAV_SRC "/userdata/app/Robit_SlamNav/NavOA_ws/src/NavOA_ros/src" CACHE PATH "NavOA src")
set(DUNE_LIB "/userdata/dune_build/libdune_model.a" CACHE FILEPATH "DUNE static library")
set(NRMP_LIB "/userdata/nrmp_build/libnrmp_solver.a" CACHE FILEPATH "NRMP static library")
set(OSQP_LIB "/home/ubuntu/Robit_SlamNav_python_cpp/third_party/osqp-install/lib/libosqpstatic.a" CACHE FILEPATH "OSQP static library")
set(RKNN_LIBRARY "/usr/lib/librknnrt.so" CACHE FILEPATH "RKNN runtime")

add_library(pan_solver STATIC pan_solver.cpp)
target_include_directories(pan_solver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${NAV_SRC}/dune
    ${NAV_SRC}/nrmp)

add_executable(pan_baseline pan_baseline.cpp)
target_include_directories(pan_baseline PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${NAV_SRC}/dune
    ${NAV_SRC}/nrmp)
target_link_libraries(pan_baseline PRIVATE
    pan_solver
    ${DUNE_LIB}
    ${NRMP_LIB}
    ${OSQP_LIB}
    ${RKNN_LIBRARY}
    m)
