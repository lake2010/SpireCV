
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>
#include "cuda_utils.h"
#include "logging.h"
#include "model.h"
#include "postprocess.h"
#include "preprocess.h"
#include "utils.h"


Logger gLogger;
using namespace nvinfer1;


void serialize_engine(std::string& wts_name, std::string& engine_name, std::string& type, float& gd, float& gw,
                      int& max_channels, int n_classes, int n_batch, int inputH, int inputW) {
    IBuilder* builder = createInferBuilder(gLogger);
    IBuilderConfig* config = builder->createBuilderConfig();
    IHostMemory* serialized_engine = nullptr;

    serialized_engine = buildEngineYolo11Seg(builder, config, DataType::kFLOAT, wts_name, gd, gw, max_channels, type, n_classes, n_batch, inputH, inputW);

    assert(serialized_engine);
    std::ofstream p(engine_name, std::ios::binary);
    if (!p) {
        std::cout << "could not open plan output file" << std::endl;
        assert(false);
    }
    p.write(reinterpret_cast<const char*>(serialized_engine->data()), serialized_engine->size());

    delete serialized_engine;
    delete config;
    delete builder;
}

bool parse_args(int argc, char** argv, std::string& wts, std::string& engine, std::string& img_dir, std::string& type,
                std::string& cuda_post_process, std::string& labels_filename, float& gd, float& gw, int& max_channels, int& n_classes, int& inputH, int& n_batch) {
    if (argc < 4)
        return false;
    if (std::string(argv[1]) == "-s" && (argc == 5 || argc == 6 || argc == 7 || argc == 8)) {
        wts = std::string(argv[2]);
        engine = std::string(argv[3]);
        std::string sub_type = std::string(argv[4]);
        if (sub_type[0] == 'n') {
            gd = 0.50;
            gw = 0.25;
            max_channels = 1024;
            type = "n";
        } else if (sub_type[0] == 's') {
            gd = 0.50;
            gw = 0.50;
            max_channels = 1024;
            type = "s";
        } else if (sub_type[0] == 'm') {
            gd = 0.50;
            gw = 1.00;
            max_channels = 512;
            type = "m";
        } else if (sub_type[0] == 'l') {
            gd = 1.0;
            gw = 1.0;
            max_channels = 512;
            type = "l";
        } else if (sub_type[0] == 'x') {
            gd = 1.0;
            gw = 1.50;
            max_channels = 512;
            type = "x";
        } else {
            return false;
        }
        
        if (argc == 6) {
            n_classes = atoi(argv[5]);
        }
        if (argc == 7) {
            n_classes = atoi(argv[5]);
            inputH = atoi(argv[6]);
        }
        if (argc == 8) {
            n_classes = atoi(argv[5]);
            inputH = atoi(argv[6]);
            n_batch = atoi(argv[7]);
        }
    } else if (std::string(argv[1]) == "-d" && argc == 6) {
        engine = std::string(argv[2]);
        img_dir = std::string(argv[3]);
        cuda_post_process = std::string(argv[4]);
        labels_filename = std::string(argv[5]);
    } else {
        return false;
    }
    return true;
}

int main(int argc, char** argv) {
    // yolo11_seg -s ../models/yolo11n-seg.wts ../models/yolo11n-seg.fp32.trt n
    // yolo11_seg -d ../models/yolo11n-seg.fp32.trt ../images c coco.txt
    cudaSetDevice(kGpuId);
    std::string wts_name;
    std::string engine_name;
    std::string img_dir;
    std::string type;
    std::string cuda_post_process;
    std::string labels_filename = "coco.txt";
    int model_bboxes;
    float gd = 0.0f, gw = 0.0f;
    int max_channels = 0;
    int n_classes = 80;
    int n_batch = 1;
    int inputH = 640;
    int inputW = 640;

    if (!parse_args(argc, argv, wts_name, engine_name, img_dir, type, cuda_post_process, labels_filename, gd, gw,
                    max_channels, n_classes, inputH, n_batch)) {
        std::cerr << "Arguments not right!" << std::endl;
        std::cerr << "./yolo11_seg -s [.wts] [.engine] [n/s/m/l/x] n_class inputHW n_batch  // serialize model to plan file" << std::endl;
        // std::cerr << "./yolo11_seg -d [.engine] ../images  [c/g] coco_file// deserialize plan file and run inference"
        //           << std::endl;
        return -1;
    }
    std::cout << "n_classes: " << n_classes << std::endl;
    std::cout << "max_batch: " << n_batch << std::endl;
    inputW = inputH;
    std::cout << "inputH: " << inputH << ", inputW: " << inputW << std::endl;

    // Create a model using the API directly and serialize it to a file
    if (!wts_name.empty()) {
        serialize_engine(wts_name, engine_name, type, gd, gw, max_channels, n_classes, n_batch, inputH, inputW);
        return 0;
    }

    return 0;
}
