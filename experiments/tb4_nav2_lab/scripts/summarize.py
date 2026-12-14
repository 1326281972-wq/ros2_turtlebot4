#!/usr/bin/env python3
"""按固定分母统计三点导航：未执行目标也不能算成功，不把软件成功当碰撞验收。"""
import argparse  # 读取实验CSV与预定轮数。
import csv  # 读取原始记录。
from pathlib import Path  # 生成逐轮统计表。


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file')  # patrol.py输出的原始记录。
    parser.add_argument('--rounds', type=int, default=10)  # 必须事先固定实验次数。
    parser.add_argument('--output', required=True)  # 保存10轮×3点统计表。
    args = parser.parse_args()
    if args.rounds <= 0:
        parser.error('rounds必须为正数')
    with open(args.csv_file, newline='') as file:
        raw = list(csv.DictReader(file))
    rows = {}  # 键为(轮数,路点)，防止把重试多算为成功。
    for row in raw:
        if row['mode'] != 'route':
            continue  # 600秒巡逻记录不混入三点成功率。
        key = (int(row['trial']), row['point'])
        if key in rows or key[1] not in ('A', 'B', 'C') or not 1 <= key[0] <= args.rounds:
            raise ValueError('重复或超出实验范围的记录，请保持每次实验独立')
        rows[key] = row['result']
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    totals = dict(A=0, B=0, C=0)
    route_success = 0
    with output.open('x', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['trial', 'A', 'B', 'C', 'route_success', 'collision_manual', 'video_file', 'notes'])
        for trial in range(1, args.rounds + 1):
            states = [rows.get((trial, point), 'NOT_RUN') for point in 'ABC']
            passed = all(state == 'SUCCEEDED' for state in states)
            route_success += int(passed)
            for point, state in zip('ABC', states):
                totals[point] += int(state == 'SUCCEEDED')
            writer.writerow([trial, *states, int(passed), '', '', ''])  # 人工栏留空，禁止伪造结果。
    for point in 'ABC':
        print(f'{point}: {totals[point]}/{args.rounds} = {totals[point]/args.rounds:.0%}')
    print(f'整组三点: {route_success}/{args.rounds} = {route_success/args.rounds:.0%}')
    print('这是软件动作结果；还须人工确认无碰撞、真实到达及视频证据。')


if __name__ == '__main__':
    main()
