"""赛后运行。按发球序号对齐视觉记录、插件实发计数和官方计分，导出首轮四阶段的逐发记录。"""
import argparse
import csv
import re
from pathlib import Path


STAGES = ['固定靶', '随机固定靶', '匀速小符', '变速大符']


def results(folder):
    with (folder / 'commands.csv').open(encoding='utf-8') as f:
        commands = list(csv.DictReader(f))
    events = re.sub(r'\x1b\[[0-9;]*m', '', (folder / 'sim.log').read_text(encoding='utf-8'))
    fired = [int(x) for x in re.findall(r'launcher blue fired .*?\(total=(\d+)\)', events)]
    rows, completed, score = [], 0, 0
    for line in events.splitlines():
        launch = re.search(r'发射指令已发送 #(\d+)', line)
        if launch:
            n = int(launch[1])
            if n != len(rows)+1 or n > len(commands) or int(commands[n-1]['shot']) != n:
                raise ValueError('发球序号不一致，请核对是否从全新的一局开始录制')
            rows.append(dict(commands[n-1], stage=STAGES[completed], points=0, total=score))
        hit = re.search(r'有效命中: .*?\+(\d+) 分 .*?累计 (\d+) 分', line)
        if hit:
            points, total = int(hit[1]), int(hit[2])
            if not rows or rows[-1]['points'] or score + points != total:
                raise ValueError('命中记录无法对应到唯一一发')
            score = total
            rows[-1].update(points=points, total=total)
        if '阶段/轮完成!' in line and 'auto_advanced=True' in line:
            if sum(bool(r['points']) for r in rows) != 5*(completed+1):
                raise ValueError('阶段与有效命中数不一致')
            completed += 1
            if completed == 4:
                break
    if completed != 4 or fired[:len(rows)] != list(range(1, len(rows)+1)):
        raise ValueError('缺少四次自动推进或插件实发记录，请先正常停止仿真再导出')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('dest', type=Path)
    args = parser.parse_args()
    rows = results(args.folder)
    args.dest.mkdir(parents=True, exist_ok=True)
    with (args.dest / 'Gazebo_逐发命中核对表.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['发球序号', '阶段', '发球图像时间_s', '预测模式', '有效命中', '本发得分', '累计得分',
                         '锁定深度_m', '重投影误差_px', '目标Yaw_deg', '目标Pitch_deg', '发球时ΔYaw_deg',
                         '发球时ΔPitch_deg', 't_fly_s', '总提前量_s', '估计角速度_rad_s', '估计角加速度_rad_s2', '转向用时_s'])
        for r in rows:
            writer.writerow([r['shot'], r['stage'], r['time_s'], r['model'], '是' if r['points'] else '否',
                             r['points'], r['total'], r['Z_m'], r['reproj_px'], r['yaw_deg'], r['pitch_deg'],
                             r['dyaw_deg'], r['dpitch_deg'], r['t_fly_s'], r['lead_s'], r['omega'], r['alpha'], r['turn_s']])
    print(f"{len(rows)} 发，{sum(bool(r['points']) for r in rows)} 中，{rows[-1]['total']} 分")


if __name__ == '__main__':
    main()
