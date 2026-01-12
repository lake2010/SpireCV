#!/bin/bash

gnome-terminal --tab -e 'bash -c  "./../../spirecv/algorithm/mot/MultipleObjectTrackerCppNodes/build/SV2MotDemo  ../../params/spirecv2/default_params.json 'detection_evaluation' ; exec bash;"'

gnome-terminal --tab -e 'bash -c  "python3 ../../spirecv/evaluator/MOTEvaluationNode.py ../../params/spirecv2/default_params.json; exec bash;"'

