cmake_minimum_required(VERSION 3.0 FATAL_ERROR)
cmake_policy(SET CMP0054 NEW)

set(CMAKE_CXX_STANDARD 17)

set(PROJECT_VERSION 0.2.0)
project(SV2ArucoCreator VERSION ${PROJECT_VERSION} LANGUAGES CXX)

add_definitions(-DAPI_EXPORTS)
set(CMAKE_BUILD_TYPE "Release")


find_package(SpireMS REQUIRED)
find_package(OpenCV 4.7 REQUIRED)
message(STATUS "OpenCV library status:")
message(STATUS "    version: ${OpenCV_VERSION}")
message(STATUS "    libraries: ${OpenCV_LIBS}")
message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")


include_directories(${SpireMS_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR})


# Public header
set(HEADS
  aruco_samples_utility.hpp
)


# Demo
add_executable(SV2FEIPadCreator feipad_creator.cpp)
target_link_libraries(SV2FEIPadCreator ${OpenCV_LIBS} ${SpireMS_LIBS})


install(TARGETS SV2FEIPadCreator
  RUNTIME DESTINATION bin
)

