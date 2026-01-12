# CMake generated Testfile for 
# Source directory: /home/amov/opencv_build/opencv_contrib-4.7.0/modules/freetype
# Build directory: /home/amov/opencv_build/opencv-4.7.0/build/modules/freetype
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(opencv_test_freetype "/home/amov/opencv_build/opencv-4.7.0/build/bin/opencv_test_freetype" "--gtest_output=xml:opencv_test_freetype.xml")
set_tests_properties(opencv_test_freetype PROPERTIES  LABELS "Extra;opencv_freetype;Accuracy" WORKING_DIRECTORY "/home/amov/opencv_build/opencv-4.7.0/build/test-reports/accuracy" _BACKTRACE_TRIPLES "/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVUtils.cmake;1752;add_test;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1352;ocv_add_test_from_target;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1110;ocv_add_accuracy_tests;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/freetype/CMakeLists.txt;24;ocv_define_module;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/freetype/CMakeLists.txt;0;")
