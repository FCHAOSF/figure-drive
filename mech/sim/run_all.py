"""SIM-M · 主入口：跑全部仿真并出图/出动画。"""
import os
import sys
import json
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config as C
from sim import analysis
from sim import revision
from sim import plots
from sim import animate
from sim import htmlview


def main(root):
    data = os.path.join(root, 'data')
    plot = os.path.join(root, 'plots')
    anim = os.path.join(root, 'animation')
    for d in (data, plot, anim):
        os.makedirs(d, exist_ok=True)

    print('[1/6] 分析（姿态 / 轨迹 / 扭矩 / 干涉 / 包络 / 适配）')
    out = analysis.run(data)
    out['data_dir'] = data
    print(f"      旋转体 {out['mass']['m_rot']:.2f} kg，静不平衡 {out['mass']['unbalance']:.2f} N·m")

    print('[2/6] 第 2 轮改型重算')
    rev = revision.run(data)
    for r in rev['rows']:
        print('      ', r[:5])

    print('[3/6] 出图')
    plots.fig_poses(out['poses'], os.path.join(plot, '01-poses.png'))
    plots.fig_joint_traj(out['dance'], os.path.join(plot, '02-joint-trajectory.png'))
    plots.fig_torque(out['dance'], os.path.join(plot, '03-torque-curves.png'))
    plots.fig_torque_budget(out['tau_budget'], os.path.join(plot, '04-torque-budget.png'))
    plots.fig_com(out['dance'], out['poses'], os.path.join(plot, '05-com-support.png'), out['mass'])
    plots.fig_interference(out['dance'], out, os.path.join(plot, '06-interference.png'))
    plots.fig_envelope(out, os.path.join(plot, '07-envelope.png'))
    plots.fig_fitcheck(out, os.path.join(plot, '08-fitcheck.png'))
    plots.fig_roll(out, os.path.join(plot, '09-shoulder-roll.png'))

    print('[4/6] 动画（MP4 + GIF）')
    animate.make(out['dance'], anim)

    print('[5/6] HTML 交互预览')
    htmlview.make(out['dance'], os.path.join(anim, 'dance-viewer.html'))

    print('[6/6] 摘要')
    summ = dict(
        mass=dict(m_rot=round(out['mass']['m_rot'], 3), unbalance=round(out['mass']['unbalance'], 3),
                  r_offset_mm=round(out['mass']['r_offset'] * 1000, 1),
                  Jzz=round(out['mass']['Jzz'], 5), m_all=round(out['mass']['m_all'], 3)),
        torque=[dict(j=b[1], req=b[6], margin=b[7], verdict=b[11]) for b in out['tau_budget']],
        dance_stat=out['dance_stat'], revision=rev['rows'],
        env=dict(r_max=round(max(out['env_dance']['rad']) * 1000, 1),
                 z_max=round(max(out['env_dance']['z']) * 1000, 1)),
    )
    with open(os.path.join(data, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    print('      done')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else
         os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
