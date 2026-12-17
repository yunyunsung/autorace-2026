"""로봇에서 급하게 만들어 main 에 들어왔던 실행 스크립트(tools/limo, tools/run_drive.sh)는 지웠다.
고장 난 tools/lane_follower_cmds.bash, tools/fps_report.py 도 지웠다. 시험은 각 패키지의 ros2 launch 로 직접 한다. 지운 스크립트를 가리키는 안내가 남아 있으면 안 된다.

실행: python3 -m pytest tests/test_robot_tools.py
"""
import re
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
REMOVED = ['tools/limo', 'tools/run_drive.sh', 'tools/lane_follower_cmds.bash', 'tools/fps_report.py']
MENTION = re.compile(r'run_drive\.sh|fps_report\.py|lane_follower_cmds\.bash|tools/limo\b|\blimo (up|go|stop|lidar|test|down|record|status|set|model|viz|fps)\b')


def test_removed_launchers_are_gone():
    assert [p for p in REMOVED if (REPO / p).exists()] == []


def test_nothing_points_to_removed_launchers():
    """docs/ 는 지난 기록이라 검사하지 않는다."""
    out = subprocess.run(['git', 'ls-files'], cwd=REPO,
                         check=True, capture_output=True, text=True).stdout
    hits = []
    for p in out.splitlines():
        if p.startswith(('docs/', 'tests/')) or p in REMOVED or not (REPO / p).is_file():
            continue
        for i, line in enumerate((REPO / p).read_text(encoding='utf-8', errors='ignore').splitlines(), 1):
            if MENTION.search(line):
                hits.append(f'{p}:{i}: {line.strip()[:100]}')
    assert hits == [], '지운 실행 스크립트를 가리키는 곳:\n' + '\n'.join(hits)
