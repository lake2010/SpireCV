# CMake generated Testfile for 
# Source directory: /home/amov/opencv_build/opencv_contrib-4.7.0/modules/saliency
# Build directory: /home/amov/opencv_build/opencv-4.7.0/build/modules/saliency
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(opencv_test_saliency "/home/amov/opencv_build/opencv-4.7.0/build/bin/opencv_test_saliency" "--gtest_output=xml:opencv_test_saliency.xml")
set_tests_properties(opencv_test_saliency PROPERTIES  LABELS "Extra;opencv_saliency;Accuracy" WORKING_DIRECTORY "/home/amov/opencv_build/opencv-4.7.0/build/test-reports/accuracy" _BACKTRACE_TRIPLES "/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVUtils.cmake;1752;add_test;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1352;ocv_add_test_from_target;/home/amov/opencv_build/opencv-4.7.0/cmake/OpenCVModule.cmake;1110;ocv_add_accuracy_tests;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/saliency/CMakeLists.txt;7;ocv_define_module;/home/amov/opencv_build/opencv_contrib-4.7.0/modules/saliency/CMakeLists.txt;0;")
