"""lane_model 엔진 출력: 흰 가로선 채널이 있는 모델(hybridnets_mt_v2·v3·v3real)은 sl_prob 를 세 번째 출력으로 더 낸다.
주차(ar_parking tape_source: mask)가 이것으로 시작선을 잡는다. da·ll 은 그대로라 차선 주행에는 영향이 없다.
검출 머리는 det_boxes (디코딩·자른 박스 xyxy)·det_scores (클래스 확률) 로 네·다섯 번째에 낸다 (ar_lane_perception 검출).

실행: python3 -m pytest tests/test_lane_model_export.py   (torch 필요, 가중치·TensorRT 는 필요 없음)
"""
import sys
from pathlib import Path

import pytest
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'lane_model'))
from lane_model.adapters import SPECS, TORCH_ADAPTERS, HybridNetsAdapter, HybridNetsMtV2Adapter  # noqa: E402
from lane_model.export_trt import Probs, output_names  # noqa: E402


class FakeHybridNets(torch.nn.Module):
    """HybridNetsBackbone 처럼 (특징, 회귀, 분류, 앵커, 분할 logits) 를 낸다"""

    def __init__(self, logits, regression=None, classification=None, anchors=None):
        super().__init__()
        self.logits = logits
        self.regression = regression if regression is not None else torch.zeros(1, 2, 4)
        self.classification = classification if classification is not None else torch.zeros(1, 2, 12)
        self.anchors = anchors if anchors is not None else torch.tensor([[[0., 0., 4., 4.], [2., 2., 6., 6.]]])

    def forward(self, x):
        return (x, self.regression, self.classification, self.anchors, self.logits)


X = torch.zeros(1, 3, 8, 8)


@pytest.mark.parametrize('model', ['hybridnets_mt_v2', 'hybridnets_mt_v3', 'hybridnets_mt_v3real', 'hybridnets_mt_v4', 'hybridnets_mt_v5', 'hybridnets_mt_v6'])
def test_multitask_models_export_sl_prob_as_third_output(model):
    """등록부(TORCH_ADAPTERS)에서 꺼낸 어댑터로 확인: v3·v3real 도 sl_prob·검출 출력을 같은 순서로 낸다"""
    assert model in SPECS
    logits = torch.randn(1, 4, 8, 8)   # [bg, 도로, 차선, 흰 가로선]
    a = TORCH_ADAPTERS[model](model)
    a.net = FakeHybridNets(logits)
    outs = Probs(a)(X)
    assert output_names(a) == ['da_prob', 'll_prob', 'sl_prob', 'det_boxes', 'det_scores']
    assert len(outs) == 5
    p = torch.softmax(logits, 1)
    torch.testing.assert_close(outs[2], p[:, 3])
    torch.testing.assert_close(outs[1], p[:, 2])
    torch.testing.assert_close(outs[0], p[:, 1] + p[:, 2] + p[:, 3])   # da 는 예전 그대로


def test_mt_v2_exports_decoded_clipped_boxes_and_scores():
    """HybridNets BBoxTransform + ClipBoxes 와 같은 식. 앵커 (y1,x1,y2,x2), 회귀 (dy,dx,dh,dw) → (x1,y1,x2,y2)"""
    anchors = torch.tensor([[[10., 20., 30., 60.],      # 중심 y 20 x 40, 높이 20 폭 40
                             [0., 0., 8., 8.]]])
    reg = torch.tensor([[[0.1, -0.25, 0.0, float(torch.log(torch.tensor(2.0)))],   # 중심 y +2, x −10, 폭 2배
                         [-1.0, -1.0, 0.0, 0.0]]])                                  # 왼쪽 위로 밀려 잘림
    cls = torch.rand(1, 2, 12)
    a = HybridNetsMtV2Adapter('hybridnets_mt_v2')
    a.net = FakeHybridNets(torch.randn(1, 4, 8, 8), reg, cls, anchors)
    x = torch.zeros(1, 3, 64, 100)   # 높이 64, 폭 100
    _, _, _, boxes, scores = Probs(a)(x)
    # 앵커 0: 중심 (x 30, y 22), 폭 80 높이 20 → x1 −10 → 0 으로 자름, x2 70, y1 12, y2 32
    torch.testing.assert_close(boxes[0, 0], torch.tensor([0., 12., 70., 32.]))
    # 앵커 1: 중심 (x −4, y −4), 8x8 → x1·y1 0 으로, x2 0, y2 0
    torch.testing.assert_close(boxes[0, 1], torch.tensor([0., 0., 0., 0.]))
    torch.testing.assert_close(scores, cls)   # 분류 머리는 이미 sigmoid 확률


def test_boxes_clip_to_input_size():
    anchors = torch.tensor([[[50., 90., 70., 110.]]])   # 중심 y 60 x 100, 20x20
    a = HybridNetsMtV2Adapter('hybridnets_mt_v2')
    a.net = FakeHybridNets(torch.randn(1, 4, 8, 8), torch.zeros(1, 1, 4), torch.zeros(1, 1, 12), anchors)
    boxes = Probs(a)(torch.zeros(1, 3, 64, 100))[3]
    torch.testing.assert_close(boxes[0, 0], torch.tensor([90., 50., 99., 63.]))   # x2 ≤ 폭−1, y2 ≤ 높이−1


def test_two_channel_models_keep_two_outputs():
    a = HybridNetsAdapter('hybridnets')
    a.net = FakeHybridNets(torch.randn(1, 3, 8, 8))
    assert output_names(a) == ['da_prob', 'll_prob']
    assert len(Probs(a)(X)) == 2


def test_adapter_infer_still_returns_da_and_ll():
    """evaluate·bench·verify 는 infer() 가 (da, ll) 두 개라고 본다"""
    a = HybridNetsMtV2Adapter('hybridnets_mt_v2')
    a.net = FakeHybridNets(torch.randn(1, 4, 8, 8))
    assert len(a.infer(X)) == 2


if __name__ == '__main__':   # pytest 없는 환경용
    for name, f in list(globals().items()):
        if name.startswith('test_'):
            f()
            print('ok', name)
