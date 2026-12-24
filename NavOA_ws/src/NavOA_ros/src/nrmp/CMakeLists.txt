cmake_minimum_required(VERSION 3.16)
project(navoa_nrmp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(OSQP_ROOT "/home/ubuntu/Robit_SlamNav_python_cpp/third_party/osqp-install" CACHE PATH "Native OSQP v1.0.0 prefix")

add_library(nrmp_solver STATIC nrmp_solver.cpp)
target_include_directories(nrmp_solver
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE ${OSQP_ROOT}/include/osqp)
target_link_libraries(nrmp_solver PUBLIC ${OSQP_ROOT}/lib/libosqpstatic.a m)

add_executable(nrmp_baseline nrmp_baseline.cpp)
target_include_directories(nrmp_baseline PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
find_package(ZLIB REQUIRED)
target_link_libraries(nrmp_baseline PRIVATE nrmp_solver ZLIB::ZLIB)
