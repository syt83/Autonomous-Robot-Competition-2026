#!/usr/bin/env python3
"""주행 녹화(mission_recorder가 만든 rosbag) 분석: 문제가 될 만한 곳을 시간순으로 뽑고 궤적 그림을 만든다. 노트북에서 실행한다.

사용:
  source /opt/ros/jazzy/setup.bash
  python3 tools/analyze_bag.py ~/bags/rec_20261028_153000        # 녹화 폴더
  python3 tools/analyze_bag.py                                  # ~/bags에서 가장 최근 녹화

출력: 요약(터미널), <녹화 폴더>/analysis.png (궤적 + 라이다로 본 벽, 단계별 색).
/perception/cube는 robot_interfaces를 source했을 때만 읽는다.
"""
import argparse
import glob
import json
import math
import os
import sys
from collections import Counter

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'drive.yaml')
LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
ROBOT_NODES = ('drive_node', 'approach_node', 'gripper_node', 'cube_node', 'twist_mux', 'mission_recorder')


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes, skipped = {}, set()
    for name, typ in types.items():
        try:
            classes[name] = get_message(typ)
        except (ModuleNotFoundError, AttributeError, ValueError):
            skipped.add(name)
    data = {name: [] for name in classes}
    while reader.has_next():
        name, raw, t = reader.read_next()
        if name in classes:
            data[name].append((t * 1e-9, deserialize_message(raw, classes[name])))
    return data, skipped


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fmt_t(t, t0):
    return f'{t - t0:6.1f}s'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='?')
    args = ap.parse_args()
    path = args.bag
    if path is None:
        recs = sorted(glob.glob(os.path.expanduser('~/bags/rec_*')))
        if not recs:
            sys.exit('~/bags에 녹화가 없음. scripts/fetch_bags.sh로 먼저 가져올 것')
        path = recs[-1]
    path = os.path.abspath(os.path.expanduser(path))
    params = yaml.safe_load(open(CONFIG))['drive_node']['ros__parameters']
    data, skipped = read_bag(path)
    get = lambda name: data.get(name, [])  # noqa: E731

    stamps = [t for msgs in data.values() for t, _ in msgs]
    if not stamps:
        sys.exit(f'{path}: 메시지가 없음')
    t0, t1 = min(stamps), max(stamps)
    print(f'녹화: {path}')
    print(f'길이 {t1 - t0:.1f}초')
    print('토픽: ' + ', '.join(f'{n} {len(m)}' for n, m in sorted(data.items())))
    if skipped:
        print(f'읽지 못한 토픽 (메시지 타입 없음): {", ".join(sorted(skipped))}')
    problems = []

    # --- 센서 끊김 ---
    print('\n[센서]')
    for name, limit in (('/scan', 0.3), ('/odom', 0.2)):
        ts = np.array([t for t, _ in get(name)])
        if len(ts) < 2:
            print(f'  {name}: 메시지 없음')
            problems.append((t0, f'{name} 녹화 없음'))
            continue
        dt = np.diff(ts)
        print(f'  {name}: {len(ts) / (ts[-1] - ts[0]):.1f} Hz, 최대 간격 {dt.max():.2f}초')
        for i in np.nonzero(dt > limit)[0]:
            problems.append((ts[i], f'{name} {dt[i]:.2f}초 끊김'))

    # --- 오도메트리 궤적 ---
    odom = [(t, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)) for t, m in get('/odom')]
    odom_arr = np.array(odom) if odom else np.zeros((0, 4))

    def pose_at(t):
        if len(odom_arr) == 0:
            return None
        i = min(np.searchsorted(odom_arr[:, 0], t), len(odom_arr) - 1)
        return odom_arr[i, 1:]

    # --- 단계 흐름 (drive_node/status) ---
    status = [(t, json.loads(m.data)) for t, m in get('/drive_node/status')]
    print('\n[단계 흐름]')
    last = None
    phase_time = Counter()
    for i, (t, s) in enumerate(status):
        key = (s.get('phase'), s.get('wall'))
        if i + 1 < len(status):
            phase_time[key] += status[i + 1][0] - t
        if key != last:
            p = s.get('pose') or [math.nan] * 3
            print(f'  {fmt_t(t, t0)}  {key[0]}/{key[1]:<10}  위치 ({p[0]:.2f}, {p[1]:.2f}) 정면 {s.get("front")}')
            last = key
    if phase_time:
        print('  상태별 시간: ' + ', '.join(f'{k[0]}/{k[1]} {v:.1f}s' for k, v in phase_time.most_common()))

    # --- 막힘·제자리 ---
    print('\n[움직임]')
    blocked = [t for t, s in status if s.get('blocked')]
    if status:
        span = status[-1][0] - status[0][0]
        print(f'  막힘(blocked) {len(blocked)}회 스캔 ({len(blocked) / max(len(status), 1) * 100:.0f}%), 기록 {span:.1f}초')
    # 2초 동안 명령은 전진인데 0.03 m도 못 감 → 걸림
    cmd = []
    for t, m in get('/cmd_vel'):
        tw = m.twist if hasattr(m, 'twist') else m
        cmd.append((t, tw.linear.x, tw.angular.z))
    stuck_since = None
    for t, v, _ in cmd:
        p_now, p_old = pose_at(t), pose_at(t - 2.0)
        if p_now is None or t - t0 < 2.0:
            continue
        if v > 0.03 and math.hypot(p_now[0] - p_old[0], p_now[1] - p_old[1]) < 0.03:
            if stuck_since is None:
                stuck_since = t
        elif stuck_since is not None:
            problems.append((stuck_since, f'전진 명령인데 {t - stuck_since + 2.0:.1f}초 동안 거의 안 움직임 (걸림·헛돎?)'))
            stuck_since = None
    # 큐브 접근 노드가 잡은 구간
    appr = [t for t, _ in get('/cmd_vel_approach')]
    if appr:
        print(f'  큐브 접근 명령 {len(appr)}개 ({fmt_t(appr[0], t0)} ~ {fmt_t(appr[-1], t0)})')
    if len(odom_arr) > 1:
        dist = np.hypot(*np.diff(odom_arr[:, 1:3], axis=0).T).sum()
        home = odom_arr[0, 1:3]
        print(f'  오도메트리 이동 {dist:.2f} m, 끝 위치가 처음 위치에서 {np.hypot(*(odom_arr[-1, 1:3] - home)):.3f} m')

    # --- 벽에 가까움 (라이다) ---
    print('\n[벽 거리]')
    yaw0 = math.radians(params.get('scan_yaw_deg', 0.0))
    sdir = params.get('scan_direction', 1.0)
    self_r = params.get('self_filter_range', 0.12)
    near_log, wall_pts = [], []
    for k, (t, m) in enumerate(get('/scan')):
        r = np.asarray(m.ranges, dtype=float)
        a = yaw0 + sdir * (m.angle_min + np.arange(len(r)) * m.angle_increment)
        a = np.arctan2(np.sin(a), np.cos(a))
        ok = np.isfinite(r) & (r > max(m.range_min, self_r))
        if not ok.any():
            continue
        front = ok & (np.abs(a) < math.radians(30))
        side = ok & (np.abs(np.abs(a) - math.pi / 2) < math.radians(30))
        near_log.append((t, r[front].min() if front.any() else math.inf, r[side].min() if side.any() else math.inf))
        p = pose_at(t)
        if p is not None and k % 3 == 0:
            ar = a[ok] + p[2]
            wall_pts.append(np.column_stack([p[0] + r[ok] * np.cos(ar), p[1] + r[ok] * np.sin(ar)]))
    if near_log:
        nl = np.array(near_log)
        print(f'  정면 ±30도 최소 {nl[:, 1].min():.3f} m, 옆 최소 {nl[:, 2].min():.3f} m')
        stop = params.get('stop_distance', 0.22)
        for limit, col, what in ((stop - 0.04, 1, '정면'), (0.13, 2, '옆')):
            close = nl[:, col] < limit
            starts = np.nonzero(close & ~np.r_[False, close[:-1]])[0]
            for i in starts:
                problems.append((nl[i, 0], f'{what} 벽 {nl[i, col]:.3f} m (기준 {limit:.2f} m 미만, 닿았을 수 있음)'))

    # --- 노드 로그 ---
    print('\n[로그 (drive_node INFO 이상, 다른 노드 WARN 이상)]')
    for _, m in get('/rosout'):
        if m.name not in ROBOT_NODES:
            continue
        t = m.stamp.sec + m.stamp.nanosec * 1e-9       # 받은 시각이 아니라 로그 시각 (녹화 전 로그도 마지막 몇 개가 들어온다)
        if m.name == 'drive_node' and m.level >= 20 or m.level >= 30:
            print(f'  {fmt_t(t, t0)} [{LEVEL.get(m.level, m.level)}] {m.name}: {m.msg}')
            if m.level >= 30:
                problems.append((t, f'{m.name}: {m.msg}'))

    # --- 큐브 ---
    cube = get('/perception/cube')
    if cube:
        seen = [t for t, m in cube if m.state in (1, 2)]
        grip = [t for t, m in cube if m.state == 3]
        print(f'\n[큐브] 보임 {len(seen)}프레임' + (f' (처음 {fmt_t(seen[0], t0)})' if seen else '')
              + (f', 그리퍼 안 {len(grip)}프레임 (처음 {fmt_t(grip[0], t0)})' if grip else ''))

    print('\n[문제 후보] (시간순)')
    if not problems:
        print('  없음')
    for t, what in sorted(problems)[:60]:
        p = pose_at(t)
        where = f' @({p[0]:.2f}, {p[1]:.2f})' if p is not None else ''
        print(f'  {fmt_t(t, t0)}{where}  {what}')
    if len(problems) > 60:
        print(f'  ... 외 {len(problems) - 60}개')

    # --- 그림 ---
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(9, 9))
    if wall_pts:
        w = np.concatenate(wall_pts)
        ax.scatter(w[:, 0], w[:, 1], s=0.3, c='0.6')
    if status:
        phases = sorted({s.get('phase') for _, s in status}, key=str)
        cmap = plt.get_cmap('tab10')
        for j, ph in enumerate(phases):
            pts = np.array([s['pose'][:2] for _, s in status if s.get('phase') == ph and s.get('pose')])
            if len(pts):
                ax.scatter(pts[:, 0], pts[:, 1], s=3, color=cmap(j % 10), label=str(ph))
    elif len(odom_arr):
        ax.plot(odom_arr[:, 1], odom_arr[:, 2], 'b-', lw=1, label='odom')
    for t, what in sorted(problems):
        p = pose_at(t)
        if p is not None:
            ax.plot(p[0], p[1], 'rx', ms=7)
            ax.annotate(f'{t - t0:.0f}s', (p[0], p[1]), fontsize=7, color='r')
    if len(odom_arr):
        ax.plot(*odom_arr[0, 1:3], 'g*', ms=15, label='start')
    ax.set_aspect('equal')
    ax.grid(True, lw=0.3)
    ax.legend(loc='best', fontsize=8)
    ax.set_title(os.path.basename(path) + ' (red x = problem, number = seconds)')
    out = os.path.join(path, 'analysis.png')
    fig.savefig(out, dpi=130, bbox_inches='tight')
    print(f'\n그림: {out}')


if __name__ == '__main__':
    main()
