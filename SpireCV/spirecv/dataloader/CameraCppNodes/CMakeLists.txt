cmake_minimum_required(VERSION 3.0 FATAL_ERROR)
cmake_policy(SET CMP0054 NEW)

set(PROJECT_VERSION 0.2.0)
project(SV2CameraCppNodes VERSION ${PROJECT_VERSION} LANGUAGES CXX)

add_definitions(-DAPI_EXPORTS)
set(CMAKE_BUILD_TYPE "Release")

## JETSON, X86_CUDA, X86_INTEL
message(STATUS "System:${CMAKE_HOST_SYSTEM_PROCESSOR}")
if(NOT DEFINED PLATFORM)
  message(FATAL_ERROR "PLATFORM NOT SPECIFIED!")
else()
  message(STATUS "PLATFORM: ${PLATFORM}")
  if(PLATFORM STREQUAL "JETSON")
    add_definitions(-DPLATFORM_JETSON)
  elseif(PLATFORM STREQUAL "X86_CUDA")
    add_definitions(-DPLATFORM_X86_CUDA)
  elseif(PLATFORM STREQUAL "X86_INTEL")
    add_definitions(-DPLATFORM_X86_INTEL)
  else()
    message(FATAL_ERROR "UNSUPPORTED PLATFORM!")
  endif()
endif()

add_definitions(-DWITH_GSTREAMER)
find_package(SpireMS REQUIRED)
find_package(OpenCV 4 REQUIRED)
message(STATUS "OpenCV library status:")
message(STATUS "    version: ${OpenCV_VERSION}")
message(STATUS "    libraries: ${OpenCV_LIBS}")
message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")


include_directories(${SpireMS_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)




include_directories(${CMAKE_CURRENT_SOURCE_DIR}/video_io/gstreamer)
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64")
  include_directories(
    "/usr/include/gstreamer-1.0"
    "/usr/local/include/gstreamer-1.0"
    "/usr/include/glib-2.0"
    "/usr/lib/aarch64-linux-gnu/glib-2.0/include"
  )
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "x86_64")
  include_directories(
    "/usr/include/gstreamer-1.0"
    "/usr/local/include/gstreamer-1.0"
    "/usr/include/glib-2.0"
    "/usr/lib/x86_64-linux-gnu/glib-2.0/include"
  )
endif()



# Public header
set(HEADS
  include/sv2_camera_base.h
  include/sv2_camera_input.h
  include/sv2_camera_read.h
)

set(SRCS
  src/sv2_camera_base.cpp
  src/sv2_camera_input.cpp
  src/sv2_camera_read.cpp
)


# add_library(sv2_aruco_det SHARED ${SRCS})
# target_link_libraries(sv2_aruco_det ${OpenCV_LIBS} ${SpireMS_LIBS})

# Demo
add_executable(SV2CameraReadingDemo camera_reading_demo.cpp ${SRCS})
target_link_libraries(SV2CameraReadingDemo ${OpenCV_LIBS} ${SpireMS_LIBS})



# install(TARGETS sv2_aruco_det
#   LIBRARY DESTINATION lib
# )
install(TARGETS SV2CameraReadingDemo
  RUNTIME DESTINATION bin
)
