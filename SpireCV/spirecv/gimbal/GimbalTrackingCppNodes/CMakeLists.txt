cmake_minimum_required(VERSION 3.0 FATAL_ERROR)
cmake_policy(SET CMP0054 NEW)

set(PROJECT_VERSION 0.2.0)
project(sv2gimbaltracking VERSION ${PROJECT_VERSION} LANGUAGES CXX)

add_definitions(-DAPI_EXPORTS)
set(CMAKE_BUILD_TYPE "Release")

find_package(SpireMS REQUIRED)
find_package(OpenCV 4 REQUIRED)
message(STATUS "OpenCV library status:")
message(STATUS "    version: ${OpenCV_VERSION}")
message(STATUS "    libraries: ${OpenCV_LIBS}")
message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")

include_directories(${SpireMS_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR})


# Public header
set(
  HEADS
  sv2_gimbal_tracking.h
)


set(SRCS
  sv2_gimbal_tracking.cpp
)


add_executable(SV2GimbalTrackingDemo SV2GimbalTrackingDemo.cpp  ${SRCS})
target_link_libraries(SV2GimbalTrackingDemo ${OpenCV_LIBS} ${SpireMS_LIBS})


