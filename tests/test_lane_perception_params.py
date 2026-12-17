"""ar_lane_perception 노드는 파라미터 기본값을 코드에 두지 않는다 (README: "기본값은 코드에 없다").
그래서 노드가 읽는 이름이 config/lane_perception.yaml 에 하나라도 없으면 노드가 시작하자마자 멈춘다.
브랜치를 합치다 YAML 줄이 빠지는 실수를 여기서 잡는다.

실행: python3 -m pytest tests/test_lane_perception_params.py   (표준 라이브러리만)
"""
import re
from pathlib import Path

PKG = Path(__file__).resolve().parents[1] / 'src' / 'ar_lane_perception'


def declared_without_default(src):
    """declare_parameter<T>("이름") 처럼 기본값 없이 선언한 이름. 이름을 문자열로 이어 붙인 건 (models.<모델>.rgb) 뺀다."""
    return set(re.findall(r'declare_parameter<.+?>\("([\w.]+)"\)', src))


def yaml_keys(text):
    """ros__parameters 아래 첫 단계 키 (들여쓰기 4칸)"""
    return set(re.findall(r'^    (\w+):', text, re.M))


def missing_keys(node_src, yaml_text):
    return sorted(declared_without_default(node_src) - yaml_keys(yaml_text))


def test_every_parameter_the_node_reads_is_in_yaml():
    node = (PKG / 'src' / 'lane_perception_node.cpp').read_text(encoding='utf-8')
    yml = (PKG / 'config' / 'lane_perception.yaml').read_text(encoding='utf-8')
    assert 'sl_tensor' in declared_without_default(node)   # 흰 가로선 출력 설정도 YAML 에서만
    assert missing_keys(node, yml) == []


def test_detects_a_dropped_yaml_line():
    node = (PKG / 'src' / 'lane_perception_node.cpp').read_text(encoding='utf-8')
    yml = (PKG / 'config' / 'lane_perception.yaml').read_text(encoding='utf-8')
    dropped = re.sub(r'^    sl_topic:.*\n', '', yml, flags=re.M)
    assert missing_keys(node, dropped) == ['sl_topic']


LANE_MODEL = Path(__file__).resolve().parents[1] / 'tools' / 'lane_model' / 'lane_model'


def adapter_tables():
    """tools/lane_model adapters.py 의 SPECS {모델: (rgb, norm, 가중치)} 와 TORCH_ADAPTERS 키. torch 없이 ast 로 읽는다."""
    import ast
    tree = ast.parse((LANE_MODEL / 'adapters.py').read_text(encoding='utf-8'))
    specs, torch_names = None, None
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            if node.targets[0].id == 'SPECS':
                specs = ast.literal_eval(node.value)
            elif node.targets[0].id == 'TORCH_ADAPTERS':
                torch_names = {k.value for k in node.value.keys}
    return specs, torch_names


def test_default_model_is_registered_with_same_preprocessing():
    """YAML 기본 모델이 export 도구에 등록돼 있고 (엔진을 만들 수 있고), 노드 전처리(rgb·norm)가 export 쪽과 같다"""
    yml = (PKG / 'config' / 'lane_perception.yaml').read_text(encoding='utf-8')
    model = re.search(r'^    model: "(\w+)"', yml, re.M).group(1)
    yaml_models = {m: (rgb == 'true', norm == 'true') for m, rgb, norm in
                   re.findall(r'^      (\w+):\s*\{rgb: (true|false),\s*norm: (true|false)\}', yml, re.M)}
    specs, torch_names = adapter_tables()
    assert model in yaml_models, f'YAML models 에 {model} 전처리가 없음 (노드가 시작하자마자 멈춤)'
    assert model in specs and model in torch_names, f'tools/lane_model 에 {model} 이 없어 엔진을 만들 수 없음'
    for m, pre in yaml_models.items():   # 모든 모델의 전처리가 export·학습 쪽과 같아야 한다
        assert m in specs, m
        assert pre == specs[m][:2], f'{m}: YAML (rgb, norm)={pre}, adapters={specs[m][:2]}'


if __name__ == '__main__':   # pytest 없는 환경용
    for name, f in list(globals().items()):
        if name.startswith('test_'):
            f()
            print('ok', name)
