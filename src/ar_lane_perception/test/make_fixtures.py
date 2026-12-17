#!/usr/bin/env python3
"""ar_lane_perception 테스트 기준값 생성. 옛 Python 인지 노드의 TensorRT 경로(tools/lane_model adapters)를 정답으로 쓴다.

검증 프레임 3장(640x360 BGR)을 test/data 에 복사하고, 모델마다 Python 이 만든 da/ll 마스크를 PNG 로 남긴다.
  ~/miniconda3/envs/dl_env/bin/python ar_lane_perception/test/make_fixtures.py
"""
import os
import shutil
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "lane_model"))
from lane_model.adapters import make_adapter  # noqa: E402

SRC = os.path.expanduser("~/lane_perception/verify_frames")
FRAMES = ["f0000.png", "f0210.png", "f0420.png"]
MODELS = ["hybridnets_v3", "yolop", "tln"]      # rgb·norm 조합: (T,T) (F,T) (T,F)
DATA = os.path.join(HERE, "data")

os.makedirs(DATA, exist_ok=True)
for f in FRAMES:
    shutil.copy(os.path.join(SRC, f), os.path.join(DATA, f))
for m in MODELS:
    ad = make_adapter(m, "trt")
    for f in FRAMES:
        bgr = cv2.imread(os.path.join(DATA, f))
        da, ll = ad.postprocess(ad.infer(ad.preprocess(bgr)))
        stem = os.path.splitext(f)[0]
        cv2.imwrite(os.path.join(DATA, f"{m}_{stem}_da.png"), da)
        cv2.imwrite(os.path.join(DATA, f"{m}_{stem}_ll.png"), ll)
        print(m, f, "da", round(float((da > 0).mean()), 4), "ll", round(float((ll > 0).mean()), 4))
