#!/usr/bin/env python3
# -*- coding:utf-8 -*-
# @Author: renjin@bit.edu.cn
# @Date  : 2024-08-07

from spirecv.dataloader.CameraNode import CameraNode
from spirecv.algorithm.common_det.YOLOv8DetNode import YOLOv8DetNode
from spirecv.visualizer.DetectionVisNode import DetectionVisNode


job_name = 'detection_evaluation'
parameter_file = '../../params/spirecv2/default_params.json'


dataloader = CameraNode(job_name, param_dict_or_file=parameter_file)
algorithm = YOLOv8DetNode(job_name, param_dict_or_file=parameter_file)
vis = DetectionVisNode(job_name, param_dict_or_file=parameter_file)
