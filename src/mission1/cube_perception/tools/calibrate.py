"""체스보드 사진으로 카메라 내부 파라미터(초점거리, 화면 중심, 왜곡)를 계산한다 (노트북 전용).

실행 예:
  python3 src/mission1/cube_perception/tools/calibrate.py ~/camera_dataset/2026-10-26 --prefix calib_chess2

체스보드는 칸 수가 아니라 안쪽 코너 수(--cols, --rows)와 한 칸 크기(--square-mm)를 준다.
9x7칸, 30 mm 체스보드면 기본값 그대로 쓰면 된다. 결과는 출력만 하고 config/camera.yaml은 직접 고친다.

찍는 법: 체스보드 전체가 화면 안에 들어오게, 30~40도로 기울이고, 화면 구석까지 옮겨 가며 자세마다 1장.
체스보드가 거의 정면인 사진만 있으면 초점거리가 정해지지 않는다.
"""
import argparse
import glob
from pathlib import Path

import cv2
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("dir", help="체스보드 사진 폴더")
parser.add_argument("--prefix", default="calib_chess", help="사진 파일 이름 앞부분")
parser.add_argument("--cols", type=int, default=8, help="안쪽 코너 가로 개수")
parser.add_argument("--rows", type=int, default=6, help="안쪽 코너 세로 개수")
parser.add_argument("--square-mm", type=float, default=30.0, help="한 칸 크기(mm)")
args = parser.parse_args()

pattern = (args.cols, args.rows)
objp = np.zeros((args.cols * args.rows, 3), np.float32)
objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square_mm
term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)

objs, imgs = [], []
size = None
for f in sorted(glob.glob(str(Path(args.dir).expanduser() / f"{args.prefix}_*.png"))):
    gray = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY)
    size = gray.shape[::-1]
    ok, corners = cv2.findChessboardCornersSB(gray, pattern)
    if not ok:  # 흰 칸이 밝으면 SB가 실패할 때가 있어 기존 방식으로 다시 찾는다
        ok, corners = cv2.findChessboardCorners(
            gray, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), term)
    print(("인식" if ok else "실패"), Path(f).name)
    if ok:
        objs.append(objp)
        imgs.append(corners)

print(f"인식 {len(imgs)}장")
if len(imgs) < 10:
    raise SystemExit("10장 이상 필요하다")

xs = np.concatenate([c[:, 0, 0] for c in imgs])
ys = np.concatenate([c[:, 0, 1] for c in imgs])
print(f"코너 범위: 가로 {xs.min():.0f}~{xs.max():.0f}, 세로 {ys.min():.0f}~{ys.max():.0f} (화면 구석까지 갈수록 좋다)")

# k3는 사진 수가 적으면 불안정해서 고정한다.
rms, k, dist, rvecs, _ = cv2.calibrateCamera(objs, imgs, size, None, None, flags=cv2.CALIB_FIX_K3)
tilts = [np.degrees(np.arccos(abs(cv2.Rodrigues(r)[0][2, 2]))) for r in rvecs]
print(f"체스보드 기울기: {min(tilts):.0f}~{max(tilts):.0f}도 (30도 이상이 여러 장 있어야 한다)")
print(f"재투영 오차 RMS {rms:.3f} px")
print(f"fx: {k[0, 0]:.1f}\nfy: {k[1, 1]:.1f}\ncx: {k[0, 2]:.1f}\ncy: {k[1, 2]:.1f}")
print("dist:", [round(float(x), 3) for x in dist.ravel()])

# 결과가 안정적인지 사진을 절반씩 나눠 다시 계산한다.
halves = []
for sub in (slice(0, None, 2), slice(1, None, 2)):
    _, kh, _, _, _ = cv2.calibrateCamera(objs[sub], imgs[sub], size, None, None, flags=cv2.CALIB_FIX_K3)
    halves.append(round(float(kh[0, 0]), 1))
print(f"절반씩 나눈 fx: {halves} (차이가 몇 px 이내면 안정적)")
