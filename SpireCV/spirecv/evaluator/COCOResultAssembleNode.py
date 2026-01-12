#!/usr/bin/env python3
# -*- coding:utf-8 -*-
# @Author: renjin@bit.edu.cn
# @Date  : 2024-08-06

"""
【节点名称】：
    COCOResultAssembleNode
【依赖项安装】：
    pip install spirems
【订阅类型】：
    spirecv_msgs::2DTargets （目标检测结果）
【发布类型】：
    无
【构造参数说明】：
    parameter_file (str): 全局参数文件
【节点参数】：
    /work_dir (str): 全局工作空间
    /inputs_fn (str): 全局评估任务输入文件夹
【备注】：
    无
"""

import threading
import os
import json
from typing import Union
from queue import Queue
from spirems import Subscriber, Publisher, def_msg, QoS
from spirecv.base.BaseNode import BaseNode


class COCOResultAssembleNode(threading.Thread, BaseNode):
    def __init__(
        self,
        job_name: str,
        ip: str = '127.0.0.1',
        port: int = 9094,
        param_dict_or_file: Union[dict, str] = None,
        specified_input_topic: str = None,
        sms_shutdown: bool = True,
        launch_next_emit: bool = False,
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
        self.result_queue = Queue()
        self.queue_pool.append(self.result_queue)

        input_topic_url = '/' + job_name + '/detector/results' if specified_input_topic is None \
            else specified_input_topic
        self._result_reader = Subscriber(
            input_topic_url, 'spirecv_msgs::2DTargets', self.results_callback,
            ip=remote_ip, port=remote_port, qos=QoS.Reliability
        )
        self.launch_next_emit = launch_next_emit
        if self.launch_next_emit:
            self._next_writer = Publisher(
                '/' + job_name + '/launch_next', 'std_msgs::Boolean',
                ip=ip, port=port, qos=QoS.Reliability
            )

        self.g_work_dir = self.get_param("/work_dir", "C:/tmp")
        self.g_inputs_fn = self.get_param("/inputs_fn", 'COCOEvalNodeInputs')
        self.avg_time_used = 0
        self.start()

    def release(self):
        BaseNode.release(self)
        self._result_reader.kill()
        if self.launch_next_emit:
            self._next_writer.kill()

    def results_callback(self, msg):
        self.result_queue.put(msg)

    def run(self):
        while self.is_running():
            msg = self.result_queue.get(block=True)
            if msg is None:
                break

            assert 'dataset' in msg and len(msg['dataset']) > 0
            assert 'client_id' in msg and len(msg['client_id']) > 0

            path = os.path.join(self.g_work_dir, msg['dataset'], msg['client_id'])
            if not os.path.exists(path):
                os.makedirs(path)
                self.avg_time_used = 0
            if 'time_used' in msg:
                self.avg_time_used += msg['time_used']

            json_fn = os.path.join(str(path), os.path.basename(msg['file_name']) + '.json')
            with open(json_fn, 'w') as f:
                json.dump(msg, f)

            if self.launch_next_emit:
                next_msg = def_msg('std_msgs::Boolean')
                next_msg['data'] = True
                self._next_writer.publish(next_msg)

            if msg['img_id'] + 1 == msg['img_total']:
                print('Send to Evaluator!')
                inputs_dir = os.path.join(self.g_work_dir, self.g_inputs_fn)
                if not os.path.exists(inputs_dir):
                    os.makedirs(inputs_dir)
                coco_eval_input = dict()
                if self.avg_time_used > 0:
                    coco_eval_input['fps'] = 1.0 / (self.avg_time_used / msg['img_total'])
                else:
                    coco_eval_input['fps'] = 0.0
                coco_eval_input['dataset'] = msg['dataset']
                coco_eval_input['coco_dt_dir'] = path
                coco_eval_input['client_id'] = msg['client_id']
                with open(os.path.join(str(inputs_dir), msg['client_id'] + '.json'), 'w') as f2:
                    json.dump(coco_eval_input, f2)

        self.release()
        print('{} quit!'.format(self.__class__.__name__))
