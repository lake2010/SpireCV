#!/usr/bin/env python3
# -*- coding:utf-8 -*-
# @Author: renjin@bit.edu.cn
# @Date  : 2024-08-06


"""
【节点名称】：
    YOLOv11DetNode
【依赖项安装】：
    pip install spirems
    pip install ultralytics
【订阅类型】：
    sensor_msgs::CompressedImage （输入图像）
【发布类型】：
    spirecv_msgs::2DTargets （检测结果）
    sensor_msgs::CompressedImage （可视化结果，需借助可视化工具）
    std_msgs::Boolean （如果输入节点是数据集，则检测完成发布该话题让输入节点继续工作）
【构造参数说明】：
    parameter_file (str): 全局参数文件
    sms_shutdown (bool): 是否接收全局关闭信号，如果需要长期后台执行，建议设置为False
    specified_input_topic (str): 指定输入的话题地址
    specified_output_topic (str): 指定输出的话题地址
    realtime_det (bool): 是否是实时检测器，设置为True可以降低延迟，但可能会产生丢帧
【节点参数】：
    confidence (float): 目标得分阈值
    nms_thresh (float): NMS后处理参数
    dataset_name (str): 数据集名称
    pt_model (str): 加载模型名称
【备注】：
    无
"""

from ultralytics import YOLO
import threading
from queue import Queue
import numpy as np
import time
from typing import Union
from spirems import Subscriber, Publisher, cvimg2sms, sms2cvimg, def_msg, QoS
from spirecv.base.BaseNode import BaseNode
import argparse


def trans_det_results(det_results):
    sms_results = def_msg('spirecv_msgs::2DTargets')

    sms_results["file_name"] = ""
    sms_results["height"] = int(det_results.orig_shape[0])
    sms_results["width"] = int(det_results.orig_shape[1])
    sms_results["targets"] = []
    cls = det_results.boxes.cls.cpu().numpy().astype(np.float64)
    conf = det_results.boxes.conf.cpu().numpy().astype(np.float64)
    xywh = det_results.boxes.xywh.cpu().numpy().astype(np.float64)
    for i in range(len(cls)):
        ann = dict()
        ann["category_name"] = det_results.names[int(cls[i])].strip().replace(' ', '_').lower()
        ann["category_id"] = int(cls[i])
        ann["score"] = round(conf[i], 3)
        ann["bbox"] = [round(j, 3) for j in xywh[i].tolist()]
        ann["bbox"][0] = ann["bbox"][0] - ann["bbox"][2] / 2
        ann["bbox"][1] = ann["bbox"][1] - ann["bbox"][3] / 2
        sms_results["targets"].append(ann)

    return sms_results


class YOLOv11DetNode(threading.Thread, BaseNode):
    def __init__(
        self,
        job_name: str,
        ip: str = '127.0.0.1',
        port: int = 9094,
        param_dict_or_file: Union[dict, str] = None,
        sms_shutdown: bool = True,
        launch_next_emit: bool = True,
        specified_input_topic: str = None,
        specified_output_topic: str = None,
        realtime_det: bool = False,
        remote_ip: str = '127.0.0.1',
        remote_port: int = 9094
    ):
        threading.Thread.__init__(self)
        BaseNode.__init__(
            self,
            self.__class__.__name__,
            job_name,
            ip=ip,
            port=port,
            param_dict_or_file=param_dict_or_file,
            sms_shutdown=sms_shutdown
        )
        input_url = '/' + job_name + '/sensor/image_raw'
        if specified_input_topic is not None:
            input_url = specified_input_topic

        output_url = '/' + job_name + '/detector/results'
        if specified_output_topic is not None:
            output_url = specified_output_topic

        self.realtime_det = realtime_det
        self.job_queue = Queue()
        self.queue_pool.append(self.job_queue)

        self._image_reader = Subscriber(
            input_url, 'sensor_msgs::CompressedImage', self.image_callback,
            ip=ip, port=port, qos=QoS.Reliability
        )
        self._result_writer = Publisher(
            output_url, 'spirecv_msgs::2DTargets',
            ip=remote_ip, port=remote_port, qos=QoS.Reliability
        )
        self._show_writer = Publisher(
            '/' + job_name + '/detector/image_results', 'sensor_msgs::CompressedImage',
            ip=ip, port=port
        )
        self.launch_next_emit = launch_next_emit
        if self.launch_next_emit:
            self._next_writer = Publisher(
                '/' + job_name + '/launch_next', 'std_msgs::Boolean',
                ip=ip, port=port, qos=QoS.Reliability
            )

        self.confidence = self.get_param("confidence", 0.001)
        self.nms_thresh = self.get_param("nms_thresh", 0.60)
        self.imgsz = self.get_param("imgsz", 640)
        self.dataset_name = self.get_param("dataset_name", "coco_detection")
        self.pt_model = self.get_param("pt_model", "yolov11x.pt")

        self._detector = YOLO(self.pt_model)  # load an official model
        self.infer_n_ims = 0
        self.infer_time3 = 0.0
        self.infer_time2 = 0.0
        self.infer_time1 = 0.0

        self.start()

    def release(self):
        BaseNode.release(self)
        self._image_reader.kill()
        self._result_writer.kill()
        self._show_writer.kill()
        self._next_writer.kill()
        self._image_reader.join()
        self._result_writer.join()
        self._show_writer.join()
        self._next_writer.join()

    def image_callback(self, msg):
        if self.realtime_det:
            if not self.job_queue.empty():
                self.job_queue.queue.clear()
        self.job_queue.put(msg)

    def run(self):
        while self.is_running():
            msg = self.job_queue.get(block=True)
            if msg is None:
                break

            t1 = time.time()
            file_name = msg['file_name'] if 'file_name' in msg else ''
            img = sms2cvimg(msg)
            self.infer_n_ims += 1
            self.infer_time1 += time.time() - t1
            print('avg-infer time1: {}'.format(self.infer_time1 / self.infer_n_ims))

            t1 = time.time()
            # DO Object Detection
            results = self._detector(img, conf=self.confidence, iou=self.nms_thresh, imgsz=self.imgsz)
            res_msg = trans_det_results(results[0])
            res_msg['file_name'] = file_name
            res_msg['dataset'] = self.dataset_name
            if 'client_id' in msg:
                res_msg['client_id'] = msg['client_id']
            if 'file_name' in msg:
                res_msg['file_name'] = msg['file_name']
            if 'img_id' in msg:
                res_msg['img_id'] = msg['img_id']
            if 'img_total' in msg:
                res_msg['img_total'] = msg['img_total']
            res_msg['time_used'] = time.time() - t1

            self.infer_time2 += time.time() - t1
            print('avg-infer time2: {}'.format(self.infer_time2 / self.infer_n_ims))

            t1 = time.time()

            self._result_writer.publish(res_msg)

            if 'img_total' in msg and self.launch_next_emit:
                next_msg = def_msg('std_msgs::Boolean')
                next_msg['data'] = True
                self._next_writer.publish(next_msg)

            msg['spirecv_msgs::2DTargets'] = res_msg
            self._show_writer.publish(msg)

            self.infer_time3 += time.time() - t1
            print('avg-infer time3: {}, totally {} imgs'.format(self.infer_time3 / self.infer_n_ims, self.infer_n_ims))
            # END

        self.release()
        print('{} quit!'.format(self.__class__.__name__))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument(
        'config',
        help='SpireCV2 Config (.json)')
    parser.add_argument(
        '--job-name',
        type=str,
        default='live',
        help='SpireCV Job Name')
    parser.add_argument(
        '--input-topic',
        type=str,
        default='',
        help='Specified Input Topic')
    parser.add_argument(
        '--output-topic',
        type=str,
        default='',
        help='Specified Output Topic')
    parser.add_argument(
        '--ip',
        type=str,
        default='127.0.0.1',
        help='SpireMS Core IP')
    parser.add_argument(
        '--port',
        type=int,
        default=9094,
        help='SpireMS Core Port')
    args = parser.parse_args()
    print("config:", args.config)
    print("job-name:", args.job_name)

    specified_input_topic = args.input_topic if len(args.input_topic) > 0 else None
    specified_output_topic = args.output_topic if len(args.output_topic) > 0 else None

    print("input-topic:", specified_input_topic)
    print("output-topic:", specified_output_topic)
    
    node = YOLOv11DetNode(
        args.job_name, 
        launch_next_emit=False,
        realtime_det=True,
        param_dict_or_file=args.config,
        specified_input_topic=specified_input_topic,
        specified_output_topic=specified_output_topic
    )
