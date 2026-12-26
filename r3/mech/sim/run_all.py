"""SIM-M r3 · 一键复算"""
import os
import sys
import csv
import json
import numpy as np
from . import config as C
from . import analysis as A
from . import plots as PL
from . import poses as P

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def iteration(out):
    """v1（直接外推）/ v2（改型）对比。"""
    rows = []
    for v in ('v1', 'v2'):
        C.set_version(v)
        res, mins, bad = [], [], 0
        for p in P.POSES:
            a = A.scan_pose(p['q'])
            res.append(a['resid'] * 1000)
            w = min(a['clr'].values())
            mins.append(w * 1000)
            bad += sum(1 for x in a['clr'].values() if x < -2e-3)
            rows.append([v, p['key'], round(a['resid'] * 1000, 1),
                         round(w * 1000, 1), f'{min(a["clr"], key=a["clr"].get)[0]}|'
                         f'{min(a["clr"], key=a["clr"].get)[1]}',
                         round(float(a['env']['radius']) * 1000, 1),
                         round(float(np.min(a['margin'])), 2),
                         C.JNAMES[int(np.argmin(a['margin']))]])
        ms = A.D.split_mass()
        rows.append([v, '—汇总—', round(max(res), 1), round(min(mins), 1), f'违规对 {bad}',
                     round(float(ms['r_offset']) * 1000, 1), '', ''])
    with open(os.path.join(out, 'iteration.csv'), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(['版本', '姿态', '闭链残差mm', '最小间隙mm', '最紧部件对',
                     '包络半径mm', '最小扭矩余量', '最紧关节'])
        wr.writerows(rows)
    C.set_version('v2')
    return rows


def main():
    data = os.path.join(HERE, 'data')
    plt_dir = os.path.join(HERE, 'plots')
    ani = os.path.join(HERE, 'animation')
    for d in (data, plt_dir, ani):
        os.makedirs(d, exist_ok=True)

    cache = os.path.join(data, 'cache.pkl')
    if os.environ.get('REUSE') and os.path.exists(cache):
        import pickle
        print('[1-2/5] 复用缓存 …')
        with open(cache, 'rb') as f:
            it, out = pickle.load(f)
    else:
        print('[1/5] 两轮迭代对比 …')
        it = iteration(data)
        print('[2/5] 分析 …')
        C.set_version('v2')
        out = A.run(data)
        import pickle
        with open(cache, 'wb') as f:
            pickle.dump((it, out), f)
    C.set_version('v2')
    d = out['dance']

    print('[3/5] 出图 …')
    PL.fig_poses(out['poses'], os.path.join(plt_dir, '01-poses.png'))
    PL.fig_traj(d, os.path.join(plt_dir, '02-trajectory.png'))
    PL.fig_torque(d, os.path.join(plt_dir, '03-torque-curves.png'))
    PL.fig_budget(out['tau_budget'], os.path.join(plt_dir, '04-torque-budget.png'))
    PL.fig_com(d, out['poses'], os.path.join(plt_dir, '05-com-support.png'))

    # 干涉图需要时间历程
    pm = dict(hist=[], pairs={})
    for k in range(0, len(d['t']), 5):
        from . import kinematics as K
        sc = K.fk(d['Q'][k], C.H_NOM, pel=d['pel'][k])
        cl, _ = K.clearance_matrix(sc)
        mn, mk = min((v, kk) for kk, v in cl.items())
        pm['hist'].append((d['t'][k], mn, mk))
        for kk, v in cl.items():
            if kk not in pm['pairs'] or v < pm['pairs'][kk][0]:
                pm['pairs'][kk] = (v, d['t'][k])
    # 按 −2 mm 容差重算穿透统计
    stat = dict(npen=sum(1 for w in pm['hist'] if w[1] < -2e-3),
                ntot=len(pm['hist']),
                nsharp=sum(1 for w in pm['hist'] if -2e-3 <= w[1] < 6e-3))
    out['dance_stat'] = stat
    with open(os.path.join(data, 'interference-dance.csv'), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(['部件A', '部件B', '最小间隙mm', '出现时刻s', '判定'])
        for (a_, b_), (v, tt) in sorted(pm['pairs'].items(), key=lambda x: x[1][0])[:20]:
            wr.writerow([a_, b_, round(v * 1000, 1), round(tt, 2),
                         '穿透(>2mm)' if v < -2e-3 else ('贴线(<6mm)' if v < C.MIN_GAP else 'OK')])

    PL.fig_interf(d, stat, pm, os.path.join(plt_dir, '06-interference.png'))
    PL.fig_envelope(out, os.path.join(plt_dir, '07-envelope.png'))
    PL.fig_fit(out['fit'], os.path.join(plt_dir, '08-fitcheck.png'))
    import csv as _csv
    with open(os.path.join(data, 'squat-map.csv'), encoding='utf-8') as f:
        rd = list(_csv.reader(f))
        sq = [[float(x) for x in r] for r in rd[1:]]
    PL.fig_squat(sq, os.path.join(plt_dir, '09-squat-map.png'))
    PL.fig_modules(os.path.join(plt_dir, '10-modules.png'))
    PL.fig_cable(out['cable'], os.path.join(plt_dir, '11-cable.png'))
    PL.fig_compare(os.path.join(plt_dir, '12-compare.png'), out['bom']['total'],
                   out['bom']['upper'], out['mass']['m_all'])
    PL.fig_orbit(out['mass']['m_rot'], out['mass']['r_offset'],
                 os.path.join(plt_dir, '13-orbit.png'))
    PL.fig_unload(out['unload'], os.path.join(plt_dir, '14-unload.png'))

    print('[4/5] 动画 …')
    from . import animate as AN
    AN.make(d, ani, fps=25)

    print('[5/5] 交互 HTML …')
    from . import htmlview as HV
    HV.make(d, os.path.join(ani, 'fullbody-dance.html'), 30)

    # summary.json
    summ = dict(
        version='r3-mech-v2', figure=f'{C.H_NOM * 1000:.0f}mm/{C.M_NOM * 1000:.0f}g',
        dof=C.NJ,
        mass={k: round(float(v), 3) for k, v in out['mass'].items()
              if isinstance(v, (int, float))},
        com=[round(float(x) * 1000, 1) for x in out['mass']['com_rot']],
        jzz=round(float(out['mass']['Jzz']), 5),
        unbalance=round(float(out['mass']['unbalance']), 3),
        bom_full=out['bom']['total'], bom_upper=out['bom']['upper'],
        envelope_radius=round(float(max(out['env_dance']['rad'])) * 1000, 1),
        height=round(float(max(out['env_dance']['z'])) * 1000, 1),
        resid_p95=round(float(np.percentile(d['resid'] * 1000, 95)), 2),
        resid_max=round(float(d['resid'].max() * 1000), 2),
        clearance_min=round(float(min(w[1] for w in pm['hist'])) * 1000, 2),
        dance_frames=len(d['t']),
        interference=stat,
        torque=[{'j': r[1], 'servo': r[2], 'req': r[6], 'margin': r[7], 'v': r[8],
                 'verdict': r[11]} for r in out['tau_budget']],
        iteration=it,
    )
    with open(os.path.join(data, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    print('done ->', HERE)


if __name__ == '__main__':
    main()
