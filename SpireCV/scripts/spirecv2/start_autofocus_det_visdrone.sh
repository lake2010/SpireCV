#!/bin/bash
origin_path=$PWD

cd spirecv/algorithm/autofocus_det/AutoFocusDetCppNodes
mkdir build
cd build
cmake ..
make

cd $origin_path

gnome-terminal --tab -e 'bash -c  "python spirecv/dataloader/CameraNode.py params/spirecv2/camera_usb-1280x720_params.json; exec bash;"'
sleep 1
gnome-terminal --tab -e 'bash -c  "python spirecv/algorithm/common_det/YOLOv11DetJetsonTensorRTNode.py params/spirecv2/yolov11_trt_visdrone_640_params.json --job-name 640_visdrone --input-topic /live/sensor/image_raw; exec bash;"'
sleep 1
gnome-terminal --tab -e 'bash -c  "python spirecv/algorithm/common_det/YOLOv11DetJetsonTensorRTNode.py params/spirecv2/yolov11_trt_visdrone_1280_params.json --job-name 1280_visdrone --input-topic /live/sensor/image_raw; exec bash;"'
sleep 1
gnome-terminal --tab -e 'bash -c  "./spirecv/algorithm/autofocus_det/AutoFocusDetCppNodes/build/SV2AutoFocusDemo live 1280_visdrone 640_visdrone params/spirecv2/autofocus_det_params_visdrone.json; exec bash;"'
sleep 1
gnome-terminal --tab -e 'bash -c  "python spirecv/visualizer/DetectionVisNode.py /live/autofocus/image_results; exec bash;"'
