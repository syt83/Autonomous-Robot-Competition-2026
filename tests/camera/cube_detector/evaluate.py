"""저장한 원본 사진 묶음으로 검출률과 오검출률을 계산한다. ROS에 의존하지 않는다.

정답 박스가 없으므로 큐브 사진은 두 기준으로 센다.
- 후보 있음: 후보가 하나라도 잡히면 검출로 본다.
- 크기 일치: 가장 큰 후보의 폭이 라벨 거리에서 기대되는 폭의 0.5~2.0배일 때만 검출로 본다.
큐브 없는 사진은 후보가 하나라도 잡히면 오검출이다.
게이트(cam, gate_cfg)를 주면 게이트를 통과한 후보 수도 센다.
"""
import json
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import cv2

from .gate import check_all
from .geometry import CUBE_SIZE_MM
from .hsv_detector import HsvConfig, detect

FX_DEFAULT = 608.59


@dataclass
class SampleResult:
    file: str
    light: str
    cube_present: bool
    distance_cm: object
    angle: object
    n_candidates: int
    top_width: object
    size_ok: bool
    n_accepted: object = None  # 게이트를 쓰지 않으면 None


def load_samples(dirs):
    """폴더들에서 (메타데이터, PNG 경로) 목록을 읽는다. JSON과 PNG가 짝인 것만 쓴다."""
    samples = []
    for d in dirs:
        for meta_path in sorted(Path(d).glob("*.json")):
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            png = meta_path.with_suffix(".png")
            if "cube_present" in meta and png.exists():
                samples.append((meta, png))
    return samples


def evaluate_sample(meta, bgr, cfg: HsvConfig, fx=FX_DEFAULT, cam=None, gate_cfg=None) -> SampleResult:
    found = detect(bgr, cfg)
    n_accepted = None
    if cam is not None and gate_cfg is not None:
        size = (bgr.shape[1], bgr.shape[0])
        n_accepted = sum(c.accepted for c in check_all(found, cam, gate_cfg, size))
    top = found[0] if found else None
    size_ok = False
    if top is not None and meta["cube_present"] and meta.get("distance_cm"):
        expected = fx * CUBE_SIZE_MM / (meta["distance_cm"] * 10)
        size_ok = 0.5 <= top.w / expected <= 2.0
    return SampleResult(
        file=Path(meta.get("file", "")).name,
        light=meta.get("light", "unknown"),
        cube_present=bool(meta["cube_present"]),
        distance_cm=meta.get("distance_cm"),
        angle=meta.get("angle"),
        n_candidates=len(found),
        top_width=top.w if top else None,
        size_ok=size_ok,
        n_accepted=n_accepted,
    )


def evaluate(samples, cfg: HsvConfig, fx=FX_DEFAULT, cam=None, gate_cfg=None):
    results = []
    for meta, png in samples:
        bgr = cv2.imread(str(png))
        if bgr is None:
            continue
        results.append(evaluate_sample(meta, bgr, cfg, fx, cam, gate_cfg))
    return results


def summarize(results):
    """전체·조명별·거리별 집계를 돌려준다. 비율의 분모가 0이면 None이다."""
    def rate(hit, total):
        return None if total == 0 else hit / total

    cube = [r for r in results if r.cube_present]
    empty = [r for r in results if not r.cube_present]
    summary = {
        "cube_total": len(cube),
        "detected": sum(r.n_candidates > 0 for r in cube),
        "size_ok": sum(r.size_ok for r in cube),
        "empty_total": len(empty),
        "false_positive": sum(r.n_candidates > 0 for r in empty),
    }
    summary["detect_rate"] = rate(summary["detected"], summary["cube_total"])
    summary["size_ok_rate"] = rate(summary["size_ok"], summary["cube_total"])
    summary["false_positive_rate"] = rate(summary["false_positive"], summary["empty_total"])
    if results and results[0].n_accepted is not None:
        summary["gate_detected"] = sum(r.n_accepted > 0 for r in cube)
        summary["gate_false_positive"] = sum(r.n_accepted > 0 for r in empty)
        summary["gate_detect_rate"] = rate(summary["gate_detected"], summary["cube_total"])
        summary["gate_false_positive_rate"] = rate(summary["gate_false_positive"], summary["empty_total"])

    by_distance = defaultdict(lambda: [0, 0])
    by_light = defaultdict(lambda: [0, 0, 0, 0])  # 큐브 검출, 큐브 전체, 오검출, 빈 장면 전체
    for r in results:
        if r.cube_present:
            by_distance[r.distance_cm][0] += r.n_candidates > 0
            by_distance[r.distance_cm][1] += 1
            by_light[r.light][0] += r.n_candidates > 0
            by_light[r.light][1] += 1
        else:
            by_light[r.light][2] += r.n_candidates > 0
            by_light[r.light][3] += 1
    summary["by_distance"] = dict(sorted(by_distance.items(), key=lambda kv: kv[0]))
    summary["by_light"] = dict(by_light)
    return summary
