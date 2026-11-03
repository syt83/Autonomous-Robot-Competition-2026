import sys
from pathlib import Path

# 노트북에서 빌드 없이 pytest를 돌릴 때 mission2와 node.py가 쓰는 cube_perception을 import 경로에 넣는다.
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / 'test'), str(HERE.parent / 'cube_perception')]
