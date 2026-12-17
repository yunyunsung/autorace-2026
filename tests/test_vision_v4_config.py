"""비전 모델 multitask-v4 적용 설정 (2026-11-17).

v4 는 검출 12칸 구조가 같지만 1번 = fork_sign(A·B 합침), 2번 = 비움이다. A/B 는 ar_fork_sign 분류기가 정한다.
- 인지 기본 모델이 hybridnets_mt_v4 이고, 그 모델의 검출 이름표는 1번 fork_sign (모델별 이름표 det_class_names_by_model)
- 모델을 v3real 로 되돌리면 이름표도 sign_A/sign_B 그대로 (model 만 바꾸면 되게)
- ar_fork_sign 이 fork_sign 박스를 후보로 받는다 (안 받으면 표지판이 분류기로 안 가서 M7 이 방향을 못 정한다)

실행: python3 -m pytest tests/test_vision_v4_config.py   (표준 라이브러리 + PyYAML)
"""
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
PERC = yaml.safe_load((REPO / 'src/ar_lane_perception/config/lane_perception.yaml').read_text())['/**']['ros__parameters']
FORK = yaml.safe_load((REPO / 'src/ar_fork_sign/config/fork_sign.yaml').read_text())['fork_sign']['ros__parameters']
NODE = (REPO / 'src/ar_lane_perception/src/lane_perception_node.cpp').read_text()


def names_for(model):
    """노드와 같은 규칙: det_class_names_by_model.<모델> 이 있으면 그것, 없으면 det_class_names."""
    return PERC.get('det_class_names_by_model', {}).get(model) or PERC['det_class_names']


def test_default_model_is_v6():
    # 11-18 v4 → v5 → v6 (release multitask-v6, v5 는 사용 금지). 검출 12칸·이름표는 v4 와 같다
    assert PERC['model'] == 'hybridnets_mt_v6'
    for m in ('hybridnets_mt_v4', 'hybridnets_mt_v5', 'hybridnets_mt_v6'):
        assert PERC['models'][m] == {'rgb': True, 'norm': True}
    for m in ('hybridnets_mt_v5', 'hybridnets_mt_v6'):
        assert names_for(m) == names_for('hybridnets_mt_v4')


def test_v4_names_fork_sign_and_keeps_other_slots():
    v4, v3 = names_for('hybridnets_mt_v4'), names_for('hybridnets_mt_v3real')
    assert len(v4) == 12
    assert v4[1] == 'fork_sign'
    assert v4[2] not in ('sign_A', 'sign_B')
    for i in (0, 3, 4, 5, 6, 7, 8, 9, 10, 11):   # 나머지 칸은 v3real 과 같은 뜻 (신호등 6~9 등 미션 노드가 번호로 씀)
        assert v4[i] == v3[i], i


def test_v3real_names_unchanged():
    assert names_for('hybridnets_mt_v3real')[1:3] == ['sign_A', 'sign_B']


def test_node_reads_per_model_names():
    assert '"det_class_names_by_model." + model' in NODE


def test_fork_sign_accepts_v4_box():
    assert 'fork_sign' in FORK['candidate_classes']
    assert {'sign_A', 'sign_B'} <= set(FORK['candidate_classes'])   # v3real 로 되돌려도 그대로
