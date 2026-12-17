"""Model adapters. Pre/post-processing follows training_code_v2.zip (ego-lane-v2):

- train_seg.py: EgoDataset.__getitem__, ADAPTERS, crop, IoU
- eval_ensemble.py: prep, load
- make_ego_lane_labels.py (repo): 1280x720 -> 640x360 with INTER_AREA

Input is 640x360 BGR, padded 12px top and bottom with (114,114,114) to 640x384.
Outputs are cropped back to 640x360 and thresholded with >= 0.5 in training evaluation.
"""
import importlib
import os
import sys
from argparse import Namespace

import cv2
import numpy as np
import torch

PAD = 12
IN_W, IN_H = 640, 360
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)

HOME = os.path.expanduser("~")
RELEASE_DIR = os.path.join(HOME, "lane_perception", "release")
WEIGHT_DIR = os.path.join(RELEASE_DIR, "ego-lane-v2")
ENGINE_DIR = os.path.join(HOME, "lane_perception", "engines")
THIRD_PARTY = os.path.join(HOME, "lane_perception", "third_party")

# name: (rgb, imagenet_norm, weight file relative to RELEASE_DIR)
# hybridnets_v3 is the same network as hybridnets, fine-tuned from it (hybridnets_v3_seed0, best epoch 25).
# It keeps its own name so the v2 weight and engine stay usable.
SPECS = {
    "tln": (True, False, "ego-lane-v2/tln_large_v2_best_da.pt"),
    "yolop": (False, True, "ego-lane-v2/yolop_v2_best_da.pt"),
    "hybridnets": (True, True, "ego-lane-v2/hybridnets_v2_best_da.pt"),
    "hybridnets_v3": (True, True, "ego-lane-v3/hybridnets_v3_best_da.pt"),
    # multitask 2차 (mastic-choi/LimoPro_FOSCAR_Vision release multitask-v2). 검출 머리(12클래스)를 재학습했지만
    # 분할은 4채널(bg/도로/차선/흰가로선). da = 도로+차선+가로선, ll = 차선 (train_multitask.py 와 같다).
    "hybridnets_mt_v2": (True, True, "multitask-v2/hybridnets_mt_v2_best.pt"),
    # multitask 3차 (release multitask-v3, epoch 11). 구조·입출력이 2차와 같아 같은 어댑터를 쓴다 (state_dict 키·모양 동일 확인).
    "hybridnets_mt_v3": (True, True, "multitask-v3/hybridnets_mt_v3_best.pt"),
    # multitask 3차 + 실물 신호등 (release multitask-v3real, epoch 29). 구조·입출력이 3차와 같다. cone 은 학습 안 함.
    "hybridnets_mt_v3real": (True, True, "multitask-v3real/hybridnets_mt_v3real_best.pt"),
    # multitask 4차 (release multitask-v4, epoch 35). 원본 HybridNets 에서 새로 학습했지만 구조·입출력·전처리는 v3real 과 같다
    # (state_dict 키 1502 개·모양 동일 확인). 검출 1번 = fork_sign(A·B 합침), 2번 비움: A/B 는 ar_fork_sign 분류기가 정한다.
    "hybridnets_mt_v4": (True, True, "multitask-v4/hybridnets_mt_v4_best.pt"),
    # multitask 5차 (release multitask-v5, epoch 64). v4 best 에서 이어 학습 (대회장 11-17 데이터 + 바닥 반사 증강).
    # 구조·입출력·전처리·검출 12칸은 v4 와 같다.
    "hybridnets_mt_v5": (True, True, "multitask-v5/hybridnets_mt_v5_best.pt"),
    # multitask 6차 (release multitask-v6, epoch 41). v4 best 에서 다시 학습 (v5 의 빈 DA 정답 제거 + 대회장 11-18 bag 자동 라벨).
    # 구조·입출력·전처리·검출 12칸은 v4 와 같다. v5 는 대회장에서 DA 가 통째로 꺼져 사용 금지.
    "hybridnets_mt_v6": (True, True, "multitask-v6/hybridnets_mt_v6_best.pt"),
    "yolopv2": (True, False, "ego-lane-v2/yolopv2_v2_best_da.pt"),
}


def default_weight(model, backend):
    if backend == "trt":
        return os.path.join(ENGINE_DIR, f"{model}_fp16.engine")
    return os.path.join(RELEASE_DIR, SPECS[model][2])


def ratio_fg(t):
    return t[:, 1] / (t[:, 0] + t[:, 1] + 1e-6)


def import_from_repo(repo, module, attr):
    """Same-named modules (utils, model, lib) collide across repos, so restore sys.modules after import."""
    deps = os.path.join(THIRD_PARTY, "pydeps")
    sys.path[:0] = [repo, deps]
    try:
        obj = getattr(importlib.import_module(module), attr)
    finally:
        sys.path.remove(repo)
        sys.path.remove(deps)
        prefix = os.path.abspath(repo) + os.sep
        for name, mod in list(sys.modules.items()):
            if os.path.abspath(getattr(mod, "__file__", None) or "").startswith(prefix):
                del sys.modules[name]
    return obj


class LaneModelAdapter:
    """Shared pre/post-processing. Subclasses provide load() and infer() -> (da_prob, ll_prob)."""

    def __init__(self, model, da_thresh=0.5, ll_thresh=0.5):
        self.name = model
        self.rgb, self.norm, _ = SPECS[model]
        self.da_thresh, self.ll_thresh = da_thresh, ll_thresh
        self.device = torch.device("cpu")
        self._canvas = None

    def load(self, weight_path, device):
        raise NotImplementedError

    def infer(self, tensor):
        raise NotImplementedError

    def _prep_buffers(self):
        """Allocated once on the adapter's device: padded uint8 canvas, mean and std."""
        if self._canvas is None or self._canvas.device != self.device:
            self._canvas = torch.full((IN_H + 2 * PAD, IN_W, 3), 114, dtype=torch.uint8, device=self.device)
            self._mean = torch.from_numpy(MEAN).view(3, 1, 1).to(self.device)
            self._std = torch.from_numpy(STD).view(3, 1, 1).to(self.device)

    def preprocess(self, bgr_img):
        """Same steps as preprocess_cpu, run on self.device: only the 640x360 uint8 image is copied to the GPU.

        The pad rows of the canvas stay 114 because only rows PAD..PAD+IN_H are written each frame.
        """
        if bgr_img.shape[:2] != (IN_H, IN_W):
            raise ValueError(f"expected {IN_W}x{IN_H} BGR, got {bgr_img.shape}")
        if not bgr_img.flags.writeable:  # a view on the ROS message buffer is read-only; torch warns on those
            bgr_img = bgr_img.copy()
        self._prep_buffers()
        self._canvas[PAD:PAD + IN_H].copy_(torch.from_numpy(bgr_img))
        x = self._canvas.permute(2, 0, 1)
        if self.rgb:
            x = x.flip(0)
        x = x.float() / 255.0
        if self.norm:
            x = (x - self._mean) / self._std
        return x.contiguous()[None]

    def preprocess_cpu(self, bgr_img):
        """Previous CPU version (about 11 ms for hybridnets on Orin NX 15W). Kept as the reference for preprocess."""
        if bgr_img.shape[:2] != (IN_H, IN_W):
            raise ValueError(f"expected {IN_W}x{IN_H} BGR, got {bgr_img.shape}")
        img = cv2.copyMakeBorder(bgr_img, PAD, PAD, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        if self.rgb:
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        x = img.astype(np.float32) / 255.0
        if self.norm:
            x = (x - MEAN) / STD
        return torch.from_numpy(x.transpose(2, 0, 1).copy())[None].to(self.device)

    def postprocess(self, raw_outputs):
        """Crop and threshold on the device, then copy only the 640x360 uint8 masks to the CPU.

        Same comparison as before (float32 >= thresh), so the masks are identical; the copy shrinks from
        2 x 640x384 probabilities to 2 x 640x360 bytes.
        """
        da, ll = raw_outputs
        da = (da[..., PAD:-PAD, :][0].float() >= self.da_thresh).to(torch.uint8) * 255
        ll = (ll[..., PAD:-PAD, :][0].float() >= self.ll_thresh).to(torch.uint8) * 255
        return da.cpu().numpy(), ll.cpu().numpy()


class TorchAdapter(LaneModelAdapter):
    # 엔진(export_trt) 출력 이름과 그 값. 기본은 da·ll 두 개. 흰 가로선 채널이 있는 모델은 sl_prob 를 더 낸다.
    export_names = ("da_prob", "ll_prob")

    def build(self, weight_path):
        raise NotImplementedError

    def forward(self, net, x):
        raise NotImplementedError

    def export_forward(self, net, x):
        return self.forward(net, x)

    def load(self, weight_path, device):
        self.device = torch.device(device)
        self.net = self.build(weight_path).to(self.device).eval()

    @torch.no_grad()
    def infer(self, tensor):
        return self.forward(self.net, tensor)


class TlnAdapter(TorchAdapter):
    def build(self, weight_path):
        cls = import_from_repo(os.path.join(THIRD_PARTY, "TwinLiteNetPlus"), "model.model", "TwinLiteNetPlus")
        net = cls(Namespace(config="large"))
        net.load_state_dict(torch.load(weight_path, map_location="cpu"))
        return net

    def forward(self, net, x):
        da, ll = net(x)
        return torch.softmax(da, 1)[:, 1], torch.softmax(ll, 1)[:, 1]


class YolopAdapter(TorchAdapter):
    def build(self, weight_path):
        get_net = import_from_repo(os.path.join(THIRD_PARTY, "YOLOP"), "lib.models", "get_net")
        net = get_net(False)
        net.load_state_dict(torch.load(weight_path, map_location="cpu"))
        return net

    def forward(self, net, x):
        _, da, ll = net(x)
        return ratio_fg(da), ratio_fg(ll)


def decode_boxes(anchors, regression, height, width):
    """HybridNets utils.BBoxTransform + ClipBoxes (학습 평가 postprocess 와 같은 식).

    anchors (1,N,4) = (y1, x1, y2, x2), regression (1,N,4) = (dy, dx, dh, dw) → (1,N,4) = (x1, y1, x2, y2),
    x1·y1 >= 0, x2 <= width-1, y2 <= height-1 로 자른다. 좌표는 입력 텐서(위아래 pad 포함) 기준 [px].
    """
    yc_a = (anchors[..., 0] + anchors[..., 2]) / 2
    xc_a = (anchors[..., 1] + anchors[..., 3]) / 2
    ha = anchors[..., 2] - anchors[..., 0]
    wa = anchors[..., 3] - anchors[..., 1]
    w = regression[..., 3].exp() * wa
    h = regression[..., 2].exp() * ha
    yc = regression[..., 0] * ha + yc_a
    xc = regression[..., 1] * wa + xc_a
    return torch.stack([(xc - w / 2).clamp(min=0), (yc - h / 2).clamp(min=0),
                        (xc + w / 2).clamp(max=width - 1), (yc + h / 2).clamp(max=height - 1)], dim=2)


class HybridNetsAdapter(TorchAdapter):
    def build(self, weight_path):
        cls = import_from_repo(os.path.join(THIRD_PARTY, "HybridNets"), "backbone", "HybridNetsBackbone")
        net = cls(compound_coef=3, num_classes=1, ratios=[(0.62, 1.58), (1.0, 1.0), (1.58, 0.62)],
                  scales=[2**0, 2**0.70, 2**1.32], seg_classes=2, backbone_name=None, seg_mode="multiclass")
        net.load_state_dict(torch.load(weight_path, map_location="cpu"))
        return net

    def forward(self, net, x):
        p = torch.softmax(net(x)[-1], 1)
        return p[:, 1] + p[:, 2], p[:, 2]


class HybridNetsMtV2Adapter(TorchAdapter):
    """Multitask 2차 (release multitask-v2): 검출 머리 12클래스, 분할 4채널 [bg, 도로, 차선, 흰가로선].
    추론에는 분할만 쓴다. da = 도로+차선+가로선, ll = 차선 (train_multitask.py segmentation 매핑과 같다)."""

    def build(self, weight_path):
        cls = import_from_repo(os.path.join(THIRD_PARTY, "HybridNets"), "backbone", "HybridNetsBackbone")
        # seg_classes=3 이면 분할 머리가 4채널(bg 포함)이 되어 체크포인트와 맞는다. num_classes=12 는 검출 클래스 수.
        net = cls(compound_coef=3, num_classes=12, ratios=[(0.62, 1.58), (1.0, 1.0), (1.58, 0.62)],
                  scales=[2**0, 2**0.70, 2**1.32], seg_classes=3, backbone_name=None, seg_mode="multiclass")
        net.load_state_dict(torch.load(weight_path, map_location="cpu"))
        return net

    # 엔진은 흰 가로선 확률(sl_prob)도 낸다: ar_parking 이 시작선·칸 가로선을 이것으로 잡는다 (tape_source: mask)
    # 검출: det_boxes (1,N,4) 앵커마다 박스 x1 y1 x2 y2 [px, 640x384 입력 기준], det_scores (1,N,12) 클래스 확률 (sigmoid).
    # 디코딩·자르기는 그래프 안에서 하고, 문턱·클래스별 NMS 는 ar_lane_perception (detection.cpp) 이 한다.
    # N = 앵커 수 (384x640, 5단계 x 9 = 46035). 이 출력이 없는 옛 엔진도 노드는 그대로 돈다.
    export_names = ("da_prob", "ll_prob", "sl_prob", "det_boxes", "det_scores")

    def forward(self, net, x):
        p = torch.softmax(net(x)[-1], 1)      # [bg, 도로, 차선, 흰가로선]
        return p[:, 1] + p[:, 2] + p[:, 3], p[:, 2]

    def export_forward(self, net, x):
        _, regression, classification, anchors, seg = net(x)
        p = torch.softmax(seg, 1)
        boxes = decode_boxes(anchors.to(regression.dtype), regression, x.shape[2], x.shape[3])
        return p[:, 1] + p[:, 2] + p[:, 3], p[:, 2], p[:, 3], boxes, classification


class Yolopv2Adapter(TorchAdapter):
    def build(self, weight_path):
        # train_seg.load_yolopv2_trainable, without the ZLUDA and requires_grad parts inference does not need
        torch._C._jit_set_profiling_executor(False)
        torch._C._jit_set_texpr_fuser_enabled(False)
        torch._C._jit_override_can_fuse_on_gpu(False)
        return torch.jit.load(weight_path, map_location="cpu")

    def forward(self, net, x):
        _, seg, ll = net(x)
        return ratio_fg(seg), ll[:, 0]


class TrtAdapter(LaneModelAdapter):
    """Runs an FP16 engine whose outputs are da_prob and ll_prob at 640x384 (see export_trt.py)."""

    def load(self, weight_path, device="cuda"):
        import tensorrt as trt

        self.device = torch.device("cuda")
        torch.zeros(1, device=self.device)  # initialize the CUDA context before TensorRT uses it
        self.runtime = trt.Runtime(trt.Logger(trt.Logger.WARNING))
        with open(weight_path, "rb") as f:
            self.engine = self.runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"failed to load engine: {weight_path}")
        self.ctx = self.engine.create_execution_context()
        dtypes = {trt.DataType.FLOAT: torch.float32, trt.DataType.HALF: torch.float16}
        self.outputs = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            dtype = dtypes[self.engine.get_tensor_dtype(name)]
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.input_name, self.input_dtype = name, dtype
            else:
                shape = tuple(self.engine.get_tensor_shape(name))
                self.outputs[name] = torch.empty(shape, dtype=dtype, device=self.device)
                self.ctx.set_tensor_address(name, int(self.outputs[name].data_ptr()))

    def infer(self, tensor):
        x = tensor.to(self.input_dtype)
        self.ctx.set_tensor_address(self.input_name, int(x.data_ptr()))
        stream = torch.cuda.current_stream()
        self.ctx.execute_async_v3(stream.cuda_stream)
        stream.synchronize()
        return self.outputs["da_prob"], self.outputs["ll_prob"]


TORCH_ADAPTERS = {"tln": TlnAdapter, "yolop": YolopAdapter, "hybridnets": HybridNetsAdapter,
                  "hybridnets_v3": HybridNetsAdapter, "hybridnets_mt_v2": HybridNetsMtV2Adapter,
                  "hybridnets_mt_v3": HybridNetsMtV2Adapter,
                  "hybridnets_mt_v3real": HybridNetsMtV2Adapter,
                  "hybridnets_mt_v4": HybridNetsMtV2Adapter,
                  "hybridnets_mt_v5": HybridNetsMtV2Adapter,
                  "hybridnets_mt_v6": HybridNetsMtV2Adapter, "yolopv2": Yolopv2Adapter}


def make_adapter(model, backend, weight="", device="cuda", da_thresh=0.5, ll_thresh=0.5):
    if model not in SPECS:
        raise ValueError(f"unknown model: {model}")
    if backend == "trt":
        adapter = TrtAdapter(model, da_thresh, ll_thresh)
    elif backend == "pt":
        adapter = TORCH_ADAPTERS[model](model, da_thresh, ll_thresh)
    else:
        raise ValueError(f"unknown backend: {backend}")
    adapter.load(weight or default_weight(model, backend), device)
    return adapter
