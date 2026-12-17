"""HybridNets v6 로 프레임별 DA·차선·흰 가로선 마스크 (ar_lane_perception 과 같은 전처리).
사용: python infer.py <data_dir> <hybridnets_repo> <weight> <t0> <t1>
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch

data, repo, weight, t0, t1 = Path(sys.argv[1]), sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
sys.path.insert(0, repo)
from backbone import HybridNetsBackbone  # noqa: E402

PAD, MEAN, STD = 12, np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
dev = torch.device("mps" if torch.backends.mps.is_available() else "cpu")
net = HybridNetsBackbone(compound_coef=3, num_classes=12, ratios=[(0.62, 1.58), (1.0, 1.0), (1.58, 0.62)],
                         scales=[2**0, 2**0.70, 2**1.32], seg_classes=3, backbone_name=None, seg_mode="multiclass")
net.load_state_dict(torch.load(weight, map_location="cpu"))
net = net.to(dev).eval()

d = json.load(open(data / "data.json"))
(data / "seg").mkdir(exist_ok=True)
n = 0
for f in d["/camera/color/image_raw/compressed"]:
    if not (t0 <= f["t"] <= t1):
        continue
    bgr = cv2.imread(str(data / f["file"]))
    small = cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA)
    img = cv2.copyMakeBorder(small, PAD, PAD, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    x = (cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0 - MEAN) / STD
    x = torch.from_numpy(x.transpose(2, 0, 1))[None].to(dev)
    with torch.no_grad():
        p = torch.softmax(net(x)[-1], 1)[0, :, PAD:-PAD].float().cpu().numpy()   # [bg, 도로, 차선, 흰가로선]
    da = (p[1] + p[2] + p[3] >= 0.5).astype(np.uint8)
    ll = (p[2] >= 0.5).astype(np.uint8)
    sl = (p[3] >= 0.5).astype(np.uint8)
    np.savez_compressed(data / "seg" / (Path(f["file"]).stem + ".npz"), da=da, ll=ll, sl=sl)
    n += 1
print("frames", n, "device", dev)
