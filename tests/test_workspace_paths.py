"""워크스페이스 경로 검사: 저장소를 클론한 그 자리(예: ~/autorace2026)에서 링크 없이 빌드·실행돼야 한다.

예전 위치(~/foscar_ws, ~/limo_autorace_control, ~/autorace_ws)나 src/ 로 옮기기 전 패키지 경로를
코드·스크립트·패키지 README 가 가리키면 안 된다. docs/ 는 지난 기록이라 검사하지 않는다.

실행: python3 -m pytest tests/test_workspace_paths.py
"""
import re
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OLD_WS = re.compile(r'(~|\$HOME|/home/\w+)/(foscar_ws|limo_autorace_control|autorace_ws)\b')
CODE_SUFFIX = {'.py', '.sh', '.bash', '.yaml', '.yml', '.launch', '.xml', '.cpp', '.hpp', '.txt'}


def tracked(*patterns):
    out = subprocess.run(['git', 'ls-files', *patterns], cwd=REPO, check=True,
                         capture_output=True, text=True).stdout
    return [Path(p) for p in out.splitlines()]


def checked_files():
    """검사 대상: tools/ 와 src/ 의 코드·스크립트·설정, 패키지 README (docs/ 와 이 테스트 자신 제외)."""
    files = []
    for p in tracked('tools', 'src', 'tests'):
        if not (REPO / p).exists():
            continue   # 지운 파일 (커밋 전)
        if p == Path('tests/test_workspace_paths.py'):
            continue
        if p.suffix in CODE_SUFFIX or p.suffix == '' or p.name == 'README.md':   # 확장자 없는 실행 스크립트도
            files.append(p)
    return files


def test_no_old_workspace_paths():
    hits = []
    for p in checked_files():
        for i, line in enumerate((REPO / p).read_text(encoding='utf-8', errors='ignore').splitlines(), 1):
            if OLD_WS.search(line):
                hits.append(f'{p}:{i}: {line.strip()}')
    assert hits == [], '예전 워크스페이스 경로:\n' + '\n'.join(hits)


def test_repo_relative_paths_exist():
    """$REPO/…, $_AR_REPO/…, ~/autorace2026/… 로 가리킨 저장소 안 파일이 실제로 있어야 한다 (install/ 은 빌드 산출물이라 제외)."""
    ref = re.compile(r'(?:\$\{?(?:REPO|_AR_REPO)\}?"?|~/autorace2026)/([\w./-]+)')
    missing = []
    for p in checked_files():
        for i, line in enumerate((REPO / p).read_text(encoding='utf-8', errors='ignore').splitlines(), 1):
            for rel in ref.findall(line):
                rel = rel.rstrip('.').rstrip('"')
                if rel.split('/')[0] in ('install', 'build', 'log') or '$' in rel:
                    continue
                if not (REPO / rel).exists():
                    missing.append(f'{p}:{i}: {rel}')
    assert missing == [], '없는 경로:\n' + '\n'.join(missing)


def test_bag_tools_load_lane_model_from_same_repo():
    for p in ('tools/bag_viz.py', 'tools/bag_departures.py'):
        src = (REPO / p).read_text(encoding='utf-8')
        assert 'expanduser("~/autorace2026/tools/lane_model")' not in src, p
        assert 'os.path.realpath(__file__)' in src and '"lane_model"' in src, p
        assert 'os.path.join(REPO, "src", "autorace_control")' in src, p
    assert (REPO / 'tools/lane_model').is_dir()
