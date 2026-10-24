"""촬영한 데이터셋으로 검출률·오검출률을 계산한다 (노트북 전용, ROS 불필요).

실행 예:
  python3 tests/camera/tools/evaluate.py ~/camera_dataset/2026-10-24
  python3 tests/camera/tools/evaluate.py ~/camera_dataset/* --min-area 80 --h1-hi 6
  python3 tests/camera/tools/evaluate.py ~/camera_dataset/2026-10-24 --list   # 사진별 결과

설정은 config/hsv.yaml을 읽고, 인자로 준 값만 덮어쓴다. 파일은 수정하지 않는다.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cube_detector import load_config  # noqa: E402
from cube_detector.evaluate import evaluate, load_samples, summarize  # noqa: E402


def pct(x):
    return "-" if x is None else f"{x * 100:.0f}%"


parser = argparse.ArgumentParser()
parser.add_argument("dirs", nargs="+", help="촬영 폴더 (예: ~/camera_dataset/2026-10-24)")
parser.add_argument("--config", default=None, help="설정 YAML (기본: config/hsv.yaml)")
parser.add_argument("--min-area", type=int)
parser.add_argument("--morph-kernel", type=int)
parser.add_argument("--s-min", type=int)
parser.add_argument("--v-min", type=int)
parser.add_argument("--h1-hi", type=int, help="빨강 첫 구간 위쪽 끝 (0~h1_hi)")
parser.add_argument("--h2-lo", type=int, help="빨강 둘째 구간 아래쪽 끝 (h2_lo~179)")
parser.add_argument("--roi", type=float, help="roi_top_ratio")
parser.add_argument("--list", action="store_true", help="사진별 결과 출력")
args = parser.parse_args()

cfg = load_config(args.config)
for name, attr in (("min_area", "min_area"), ("morph_kernel", "morph_kernel"), ("s_min", "s_min"),
                   ("v_min", "v_min"), ("roi", "roi_top_ratio")):
    if getattr(args, name) is not None:
        setattr(cfg, attr, getattr(args, name))
if args.h1_hi is not None:
    cfg.red_ranges[0] = (cfg.red_ranges[0][0], args.h1_hi)
if args.h2_lo is not None:
    cfg.red_ranges[1] = (args.h2_lo, cfg.red_ranges[1][1])

samples = load_samples(args.dirs)
if not samples:
    sys.exit("사진을 찾지 못했다. PNG와 JSON이 짝으로 있는 폴더를 지정한다.")
results = evaluate(samples, cfg)
s = summarize(results)

print(f"설정: red_ranges={cfg.red_ranges} s_min={cfg.s_min} v_min={cfg.v_min} "
      f"min_area={cfg.min_area} morph_kernel={cfg.morph_kernel} roi_top_ratio={cfg.roi_top_ratio}")
print(f"큐브 사진 {s['cube_total']}장: 후보 있음 {s['detected']} ({pct(s['detect_rate'])}), "
      f"크기 일치 {s['size_ok']} ({pct(s['size_ok_rate'])})")
print(f"큐브 없는 사진 {s['empty_total']}장: 오검출 {s['false_positive']} ({pct(s['false_positive_rate'])})")
print("\n거리별 검출: " + ", ".join(f"{d}cm {hit}/{tot}" for d, (hit, tot) in s["by_distance"].items()))
print("조명별: " + ", ".join(f"{k} 검출 {a}/{b} 오검출 {c}/{d}" for k, (a, b, c, d) in s["by_light"].items()))

if args.list:
    print()
    for r in results:
        mark = "큐브" if r.cube_present else "없음"
        print(f"{r.file:<45} {mark} 후보 {r.n_candidates} 폭 {r.top_width} 크기일치 {r.size_ok}")
