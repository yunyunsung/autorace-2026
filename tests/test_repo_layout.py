"""저장소 구조 검사: ROS 패키지는 모두 src/<패키지 이름>/ 에 하나씩만 있어야 한다.

실행: python3 -m pytest tests/test_repo_layout.py
"""
import re
import subprocess
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def package_xmls():
    """git 이 추적하는 package.xml (build/·install/ 같은 산출물 제외)."""
    out = subprocess.run(['git', 'ls-files', '*package.xml'], cwd=REPO, check=True,
                         capture_output=True, text=True).stdout
    return [Path(p) for p in out.split() if Path(p).name == 'package.xml']


def package_name(xml):
    return re.search(r'<name>([^<]+)</name>', (REPO / xml).read_text(encoding='utf-8')).group(1)


def test_every_package_is_in_src_under_its_own_name():
    wrong = [str(p) for p in package_xmls() if p.parts != ('src', package_name(p), 'package.xml')]
    assert wrong == [], f'src/<패키지 이름>/ 밖에 있는 패키지: {wrong}'


def test_package_names_are_unique():
    counts = Counter(package_name(p) for p in package_xmls())
    assert [n for n, c in counts.items() if c > 1] == []


def test_readme_package_tables_use_real_package_names():
    names = {package_name(p) for p in package_xmls()}
    root_table = (REPO / 'README.md').read_text(encoding='utf-8')
    missing = sorted(n for n in names if f'`{n}`' not in root_table)
    assert missing == [], f'README.md 패키지 표에 없는 패키지: {missing}'
    for readme in ('README.md', 'src/README.md'):
        rows = re.findall(r'^\| \**\[?\**`([a-z_]+)`', (REPO / readme).read_text(encoding='utf-8'), re.M)
        unknown = sorted(set(rows) - names)
        assert unknown == [], f'{readme} 패키지 표에 실제로 없는 이름: {unknown}'
