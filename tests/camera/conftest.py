import sys
from pathlib import Path

# tests/camera를 import 경로에 넣어 `import cube_detector`가 되게 한다.
sys.path.insert(0, str(Path(__file__).resolve().parent))
