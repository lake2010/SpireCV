#!/usr/bin/env python3
# -*- coding:utf-8 -*-
# @Author: renjin@bit.edu.cn
# @Date  : 2024-08-07

from spirecv.dataloader.VideoFileNode import VideoFileNode
from spirecv.algorithm.common_det.YOLOv8DetNode import YOLOv8DetNode


job_name = 'detection_evaluation'
parameter_file = '../../params/spirecv2/default_params.json'


dataloader = VideoFileNode(job_name, param_dict_or_file=parameter_file)
algorithm = YOLOv8DetNode(job_name, param_dict_or_file=parameter_file)

