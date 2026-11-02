"""mission1.launch.py record:=폴더로 남긴 프레임을 GIF 하나로 묶는다 (PIL만 사용, ffmpeg 불필요).

  python3 src/mission1/mission1/sim/gazebo/make_gif.py /tmp/rec -o docs/images/sim/mission1-gazebo.gif

화면: 왼쪽은 경기장 머리 위 카메라(col이 오른쪽, row가 위쪽, 규정 그림과 같은 방향), 오른쪽 위는 로봇 카메라
(초록 상자: 검출기가 큐브로 확정한 후보), 오른쪽 아래는 시각·단계·최근 사건.

평소에는 step 프레임마다 하나씩 빠르게 넘기고, 큐브에 다가가 잡는 구간은 모든 프레임을 느리게 보여 준다.
마지막 장면은 hold_end초 머문다. 저장소에 올리므로 크기를 작게 유지한다(기본 폭 720 px).
"""
import argparse
import json
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import arena  # noqa: E402

VIEW_M = 2 * (arena.SIDE / 2 + 0.12)    # 머리 위 카메라가 보는 폭 (make_world.overview_model과 같음)

PHASE = {
    'FIT': '출발: 바깥 벽으로 격자 맞추기',
    'GO': '중앙 앞 칸으로 이동',
    'SEARCH': '중앙에서 큐브 찾기',
    'RETURN': '큐브를 들고 출발 칸으로 복귀',
    'DONE': '출발 칸 도착',
    'FAILED': '실패',
}
APPROACH = {'ALIGN': '큐브 쪽으로 돌기', 'APPROACH': '큐브로 접근', 'CREEP': '서행해서 그리퍼 안으로',
            'CAPTURED': '그리퍼 닫기'}
KEY = ('ALIGN', 'APPROACH', 'CREEP', 'CAPTURED')


def font(size):
    for path in ('/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf', '/usr/share/fonts/truetype/nanum/NanumGothic.ttf'):
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def shade(top, info):
    """규정상 장애물과 바닥이 같은 회색이라 위에서는 잘 안 보인다. 보기 좋게 장애물 칸을 어둡게, 출발 칸을 초록으로 칠한다."""
    h = top.size[0]
    k = h / VIEW_M

    def box(c):
        x0, y0, x1, y1 = arena.cell_box(c)
        c0 = h / 2
        return (c0 + (x0 - arena.SIDE / 2) * k, c0 - (y1 - arena.SIDE / 2) * k,
                c0 + (x1 - arena.SIDE / 2) * k, c0 - (y0 - arena.SIDE / 2) * k)

    layer = Image.new('RGBA', top.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    for c in info['blocks']:
        d.rectangle(box(tuple(c)), fill=(40, 40, 45, 150))
    for c in (arena.START_A, arena.START_B):
        mine = list(c) == list(info['start'])
        d.rectangle(box(c), fill=(40, 170, 70, 110 if mine else 55))
    return Image.alpha_composite(top.convert('RGBA'), layer).convert('RGB')


def compose(rec, m, width, f_big, f_small, title, info):
    h = width // 2
    top = Image.open(rec / f'{m["n"]:05d}_top.jpg').rotate(-90, expand=True).resize((h, h))   # 오른쪽 = col, 위 = row
    if info:
        top = shade(top, info)
    cam = Image.open(rec / f'{m["n"]:05d}_cam.jpg').resize((h, h * 3 // 4))
    out = Image.new('RGB', (width, h), (24, 24, 28))
    out.paste(top, (0, 0))
    out.paste(cam, (h, 0))
    d = ImageDraw.Draw(out)
    y = h * 3 // 4 + 6
    stage = APPROACH.get(m['app']) if m['app'] in KEY else PHASE.get(m['nav'], m['nav'])
    if m.get('result'):
        stage = m['result']
    d.text((h + 10, y), f'{m["t"]:5.1f} s   {stage}', font=f_big, fill=(255, 255, 255))
    ev = m.get('event', '')
    if ev and ' 주행 ' not in ev:              # 단계 바뀜은 위 줄에 이미 나온다. 잡기·빈손·결과만 적는다
        ev = ev.split('s ', 1)[-1] if ev[:6].strip().replace('.', '').isdigit() else ev
        d.text((h + 10, y + f_big.size + 8), ev[:48], font=f_small, fill=(200, 200, 200))
    d.text((h + 10, h - f_small.size - 6), title, font=f_small, fill=(150, 150, 150))
    d.text((6, 4), '위에서 본 경기장', font=f_small, fill=(255, 255, 255))
    d.text((h + 10, h - 2 * f_small.size - 12), '오른쪽 위: 로봇 카메라 (초록 상자 = 큐브로 확정)', font=f_small,
           fill=(150, 150, 150))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('rec')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--width', type=int, default=720)
    ap.add_argument('--step', type=int, default=3, help='평소 구간은 이 프레임마다 하나 (녹화는 모의 시간 0.25 s 간격)')
    ap.add_argument('--fast-ms', type=int, default=110)
    ap.add_argument('--slow-ms', type=int, default=160)
    ap.add_argument('--hold-end', type=float, default=2.5)
    ap.add_argument('--title', default='임무 1 Gazebo 시뮬레이션')
    args = ap.parse_args()

    rec = Path(args.rec)
    meta = [json.loads(line) for line in (rec / 'frames.jsonl').read_text().splitlines() if line.strip()]
    f_big, f_small = font(max(14, args.width // 40)), font(max(11, args.width // 58))
    info = json.loads((rec / 'arena.json').read_text()) if (rec / 'arena.json').exists() else None
    if info and info.get('n', arena.N) != arena.N:     # 미니맵
        global VIEW_M
        arena.configure(info['n'])
        VIEW_M = 2 * (arena.SIDE / 2 + 0.12)
    frames, durations = [], []
    for k, m in enumerate(meta):
        key = m['app'] in KEY or m.get('result')
        if not key and k % args.step and k != len(meta) - 1:
            continue
        frames.append(compose(rec, m, args.width, f_big, f_small, args.title, info))
        durations.append(args.slow_ms if key else args.fast_ms)
    durations[-1] = int(args.hold_end * 1000)
    pal = [f.convert('P', palette=Image.ADAPTIVE, colors=128) for f in frames]
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    pal[0].save(args.out, save_all=True, append_images=pal[1:], duration=durations, loop=0, optimize=True)
    size = Path(args.out).stat().st_size / 1e6
    print(f'{args.out}: {len(frames)}장, {sum(durations) / 1000:.1f}초, {size:.1f} MB')


if __name__ == '__main__':
    main()
