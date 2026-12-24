cmake_minimum_required(VERSION 3.16)
project(navoa_dune LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(THIRDPARTY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/thirdparty")

set(RKNN_BACKEND "rknpu3" CACHE STRING "RKNN backend: rknpu2 or rknpu3")
set_property(CACHE RKNN_BACKEND PROPERTY STRINGS rknpu2 rknpu3)
if(RKNN_BACKEND STREQUAL "rknpu3")
  set(DUNE_SOURCE dune_model_rknn3.cpp)
  set(RKNN_INCLUDE "${THIRDPARTY_ROOT}/rknn3/include" CACHE PATH "rknn3_api.h")
  set(RKNN_LIBRARY "${THIRDPARTY_ROOT}/rknn3/Linux/aarch64/librknn3_api.so" CACHE FILEPATH "librknn3_api")
elseif(RKNN_BACKEND STREQUAL "rknpu2")
  set(DUNE_SOURCE dune_model.cpp)
  set(RKNN_INCLUDE "${THIRDPARTY_ROOT}/rknn" CACHE PATH "rknn_api.h")
  set(RKNN_LIBRARY "/usr/lib/librknnrt.so" CACHE FILEPATH "librknnrt")
else()
  message(FATAL_ERROR "RKNN_BACKEND must be rknpu2 or rknpu3")
endif()

add_library(dune_model STATIC ${DUNE_SOURCE})
target_include_directories(dune_model
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE ${RKNN_INCLUDE})
target_link_libraries(dune_model PUBLIC ${RKNN_LIBRARY})

add_executable(dune_baseline dune_baseline.cpp)
target_link_libraries(dune_baseline PRIVATE dune_model)
