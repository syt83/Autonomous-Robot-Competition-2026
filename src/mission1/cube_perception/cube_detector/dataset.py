"""튜닝용 원본 프레임 저장. 무손실 PNG와 촬영 조건 JSON을 한 쌍으로 만든다.

mp4 같은 손실 압축은 색을 바꾸므로 색 튜닝에 쓰지 않는다. ROS에 의존하지 않는다.
"""
import json
from datetime import datetime
from pathlib import Path

import cv2


def sample_prefix(light: str, distance_cm, angle: str) -> str:
    """파일 이름 앞부분. 큐브가 없는 장면은 distance_cm을 None으로 준다."""
    if distance_cm is None:
        return f"{light}_none"
    return f"{light}_{distance_cm}cm_{angle}"


def next_index(out_dir: Path, prefix: str) -> int:
    """같은 prefix로 이미 저장된 PNG 다음 번호를 돌려준다."""
    out_dir = Path(out_dir)
    if not out_dir.exists():
        return 1
    return len(list(out_dir.glob(f"{prefix}_*.png"))) + 1


def save_sample(out_dir, bgr, meta: dict, prefix: str) -> Path:
    """원본 프레임(BGR)과 메타데이터를 저장하고 PNG 경로를 돌려준다."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{prefix}_{next_index(out_dir, prefix):02d}"
    png = out_dir / f"{stem}.png"
    if not cv2.imwrite(str(png), bgr):
        raise OSError(f"이미지를 저장하지 못했다: {png}")
    record = dict(meta)
    # 자동 노출·화이트밸런스일 때 드라이버는 실제 적용값을 알려 주지 않는다.
    # 대신 영상 평균 색(BGR)을 남겨 조명 상태를 가늠할 수 있게 한다.
    record.update(
        mean_bgr=[round(float(v), 1) for v in bgr.reshape(-1, 3).mean(axis=0)],
        file=png.name,
        saved_at=datetime.now().isoformat(timespec="seconds"),
        height=int(bgr.shape[0]),
        width=int(bgr.shape[1]),
    )
    (out_dir / f"{stem}.json").write_text(
        json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
    return png
