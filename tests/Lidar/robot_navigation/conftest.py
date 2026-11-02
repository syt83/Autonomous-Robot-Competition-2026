import sys
from pathlib import Path

# 임무 2 실험 코드가 쓰는 mission2.controller를 빌드 없이 import하도록 tests/mission2를 경로에 넣는다.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'mission2'))
