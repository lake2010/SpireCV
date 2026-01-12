# CMake generated Testfile for 
# Source directory: /home/amov/opencv_build/opencv_contrib-4.7.0/modules/structured_light
# Build directory: /home/amov/opencv_build/opencv-4.7.0/build/modules/structured_light
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(opencv_test_structured_light "/home/amov/opencv_build/opencv-4.7.0/build/bin/opencv_test_structured_light" "--gtest_output=xml:opencv_test_structured_light.xml")
set_tests_properties(opencv_test_structured_light PROPERTIES  LABELS "Extra;opencv_structured_light;Accuracy" WORKING_DIRECTORY "/home/amov/opencv_build/opencv-4.7.0/build/test-reports/accuracy" _BACKTRACE_TRIPLES "/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVUtils.cmake;1752;add_test;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1352;ocv_add_test_from_target;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1110;ocv_add_accuracy_tests;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/structured_light/CMakeLists.txt;2;ocv_define_module;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/structured_light/CMakeLists.txt;0;")
