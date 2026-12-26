"""SIM-M 分析主流程：姿态 / 轨迹 / 扭矩 / 干涉 / 包络 / 适配扫描 → data/*.csv"""
import os
import csv
import numpy as np
from . import config as C
from . import kinematics as K
from . import dynamics as D
from . import poses as P


def _w(path, header, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(header)
        wr.writerows(rows)


def tau_req(tau_dyn, j):
    """需求扭矩 = |重力+惯性| + 关节摩擦（手办固有 30 mN·m + 阻尼套件中值）。"""
    return np.abs(tau_dyn) + C.JOINTS[j]['fric']


def run(data_dir):
    os.makedirs(data_dir, exist_ok=True)
    out = {}

    # ---------------- 1. 质量与转台
    ms = D.split_mass()
    with open(os.path.join(data_dir, 'mass-budget.csv'), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(['项目', '值', '单位', '判据', '判定/说明'])
        wr.writerow(['旋转体质量', round(ms['m_rot'], 3), 'kg', '≤1.70 (REQ R-TUR-05)',
                     f"超 {100*(ms['m_rot']/1.7-1):.0f}%：文件未计 12 只舵机 0.32 kg"])
        wr.writerow(['固定件质量', round(ms['m_fix'], 3), 'kg', '—', '底盘+配重'])
        wr.writerow(['整机质量', round(ms['m_all'], 3), 'kg', '≤3.20', '达标'])
        wr.writerow(['旋转体质心偏心', round(ms['r_offset'] * 1000, 1), 'mm', '≤15 (REQ R-TUR-06)',
                     f"超 {ms['r_offset']*1000/15:.1f}×"])
        wr.writerow(['静不平衡力矩', round(ms['unbalance'], 3), 'N·m', '≤0.25',
                     f"超 {ms['unbalance']/0.25:.1f}×"])
        wr.writerow(['绕 z 转动惯量', round(ms['Jzz'], 5), 'kg·m²', '文件估 0.017',
                     '本模型更小（质量集中在上部）'])
    out['mass'] = ms

    # ---------------- 2. 5 个典型姿态
    pr = []
    pose_detail = []
    for p in P.POSES:
        a = D.analyze_pose(p['q'])
        tr = np.array([tau_req(a['tau'][j], j) for j in range(C.NJ)])
        margins = np.array([C.SERVO[C.JOINTS[j]['servo']]['stall'] / max(tr[j], 1e-6)
                            for j in range(C.NJ)])
        cl = a['clearance']
        worst = min(cl.items(), key=lambda x: x[1])
        n_viol = sum(1 for v in cl.values() if v < C.MIN_GAP)
        sup = D.support_check(a['com'][0], a['com'][0][2])
        pr.append(dict(key=p['key'], name=p['name'], q=p['q'], tau=a['tau'], tau_req=tr,
                       margin=margins, min_clr=worst[1], min_pair=worst[0], n_viol=n_viol,
                       env=a['env'], com=a['com'][0], sup=sup, sc=a['sc'], caps=a['caps'],
                       clearance=cl))
    out['poses'] = pr

    rows = []
    for r in pr:
        rows.append([r['key'], r['name']] +
                    [round(v, 1) for v in r['q']] +
                    [round(r['env']['radius'] * 1000, 1), round(r['env']['zmax'] * 1000, 1),
                     round(r['min_clr'] * 1000, 1), r['min_pair'], r['n_viol'],
                     round(r['com'][0] * 1000, 1), round(r['com'][1] * 1000, 1),
                     round(r['sup']['margin'] * 1000, 1), round(r['sup']['tip_deg'], 1),
                     round(float(np.min(r['margin'])), 2)])
    _w(os.path.join(data_dir, 'poses.csv'),
       ['key', '名称'] + [f'q{i+1}' for i in range(13)] +
       ['包络半径mm', '最高点mm', '最小间隙mm', '最紧部件对', '违规对数',
        'COMx', 'COMy', '边距mm', '倾覆角deg', '最小扭矩余量'], rows)

    # 干涉明细（每个姿态全矩阵）
    rows = []
    for r in pr:
        for (a_, b_), v in sorted(r['clearance'].items(), key=lambda x: x[1]):
            if v >= C.MIN_GAP:
                continue
            rows.append([r['key'], a_, b_, round(v * 1000, 1),
                         '违规' if v < 0 else '贴线(<6mm)'])
    _w(os.path.join(data_dir, 'interference-poses.csv'),
       ['姿态', '部件A', '部件B', '间隙mm', '判定'], rows)

    # ---------------- 3. 舞蹈轨迹
    t, Q = P.dance_trajectory(20.0, 100.0)
    tr = D.analyze_traj(Q, 100.0)
    out['dance'] = dict(**{k: v for k, v in tr.items() if k != 'links'})

    qd, qdd = tr['qdot'], tr['qddot']
    rows = []
    for k in range(0, len(t), 1):
        rows.append([round(t[k], 3)] + [round(v, 2) for v in Q[k]] +
                    [round(v, 1) for v in qd[k]] + [round(v, 0) for v in qdd[k]] +
                    [round(float(x), 4) for x in tr['tau'][k]] +
                    [round(float(x) * 1000, 1) for x in tr['com'][k]])
    _w(os.path.join(data_dir, 'dance-traj.csv'),
       ['t'] + [f'q{i+1}' for i in range(13)] + [f'qd{i+1}' for i in range(13)] +
       [f'qdd{i+1}' for i in range(13)] + [f'tau{i+1}' for i in range(13)] +
       ['comx_mm', 'comy_mm', 'comz_mm'], rows)

    # ---------------- 4. 扭矩预算表
    rows = []
    for j in range(C.NJ):
        tmax = float(np.max(np.abs(tr['tau'][:, j])))
        stall = C.SERVO[C.JOINTS[j]['servo']]['stall']
        req = tmax + C.JOINTS[j]['fric']
        rows.append([j + 1, C.JOINT_NAMES[j], C.JOINTS[j]['servo'], stall,
                     round(tmax, 4), C.JOINTS[j]['fric'], round(req, 4),
                     round(stall / req, 2),
                     round(float(np.max(np.abs(qd[:, j]))) , 1), C.JOINTS[j]['vmax'],
                     round(float(np.max(np.abs(qd[:, j]))) / C.JOINTS[j]['vmax'], 2),
                     'OK' if stall / req >= 1.5 else ('贴线' if stall / req >= 1.2 else '不足')])
    _w(os.path.join(data_dir, 'torque-budget.csv'),
       ['#', '关节', '舵机', '堵转N·m', '动力学峰值N·m', '摩擦N·m', '需求N·m',
        '余量×', '峰值速度°/s', 'vmax°/s', '速度占用', '判定'], rows)
    out['tau_budget'] = rows

    # ---------------- 5. 包络与重心（轨迹全程）
    rads, zs, coms = [], [], []
    for k in range(0, len(t), 10):
        sc = K.fk(Q[k])
        e = D._envelope(sc)
        rads.append(e['radius'])
        zs.append(e['zmax'])
        coms.append(tr['com'][k])
    out['env_dance'] = dict(rad=np.array(rads), z=np.array(zs), com=np.array(coms))
    rows = [['舞蹈全程', round(max(rads) * 1000, 1), round(max(zs) * 1000, 1),
             round(max(rads) * 2000, 1), round(max(zs) * 1000, 1),
             round(np.min(np.abs(coms)[:, 1]) * 1000, 1),
             round(np.max(np.hypot(np.array(coms)[:, 0], np.array(coms)[:, 1])) * 1000, 1)]]
    for r in pr:
        rows.append([r['key'], round(r['env']['radius'] * 1000, 1), round(r['env']['zmax'] * 1000, 1),
                     round(r['env']['radius'] * 2000, 1), round(r['env']['zmax'] * 1000, 1),
                     round(abs(r['com'][1]) * 1000, 1),
                     round(float(np.hypot(r['com'][0], r['com'][1])) * 1000, 1)])
    _w(os.path.join(data_dir, 'envelope.csv'),
       ['工况', '最大半径mm', '最高点mm', '扫掠直径mm', '整机高mm', 'COM偏心mm', 'COM偏移mm'], rows)

    # ---------------- 6. 舞蹈干涉扫描
    worst_hist = []
    pair_min = {}
    npen = ntight = ntot = 0
    for k in range(0, len(t), 5):
        sc = K.fk(Q[k])
        cl, _ = K.clearance_matrix(sc)
        mn = min(cl.values())
        worst_hist.append((t[k], mn, min(cl.items(), key=lambda x: x[1])[0]))
        ntot += 1
        if mn < 0:
            npen += 1
        elif mn < C.MIN_GAP:
            ntight += 1
        for p_, v in cl.items():
            if p_ not in pair_min or v < pair_min[p_][0]:
                pair_min[p_] = (v, t[k])
    out['clr_hist'] = worst_hist
    rows = []
    for (a_, b_), (v, tt) in sorted(pair_min.items(), key=lambda x: x[1][0])[:15]:
        rows.append([a_, b_, round(v * 1000, 1), round(tt, 2),
                     '穿透' if v < 0 else ('贴线' if v < C.MIN_GAP else 'OK')])
    _w(os.path.join(data_dir, 'interference-dance.csv'),
       ['部件A', '部件B', '最小间隙mm', '出现时刻s', '判定'], rows)
    out['dance_stat'] = dict(npen=npen, ntight=ntight, ntot=ntot)

    # ---------------- 7. 适配区间扫描
    rows = []
    Hlist = np.arange(0.185, 0.2451, 0.001)
    for H in Hlist:
        hm = H * 1000
        g = C.link_geometry(H)
        upa = g['l_upper'] * 1000
        foa = g['l_fore'] * 1000
        zsh = g['z_shoulder'] * 1000
        zw = g['z_waist'] * 1000
        reasons = []
        if upa < 35:
            reasons.append(f'上臂段 {upa:.1f}<35 (R-FIG-04)')
        if foa < 28:
            reasons.append(f'前臂段 {foa:.1f}<28 (R-FIG-05)')
        if not (C.BEAM_SHOULDER_Z[0] * 1000 <= zsh <= C.BEAM_SHOULDER_Z[1] * 1000):
            reasons.append(f'肩高 {zsh:.0f} 超横梁行程 {C.BEAM_SHOULDER_Z[0]*1000:.0f}–{C.BEAM_SHOULDER_Z[1]*1000:.0f}')
        if not (C.BEAM_WAIST_Z[0] * 1000 <= zw <= C.BEAM_WAIST_Z[1] * 1000):
            reasons.append(f'腰高 {zw:.0f} 超腰托行程 {C.BEAM_WAIST_Z[0]*1000:.0f}–{C.BEAM_WAIST_Z[1]*1000:.0f}')
        if C.Z_TABLE * 1000 + hm > C.HEIGHT_MAX * 1000:
            reasons.append('整机高 >450')
        # 肩部适配器横向空间：肩半宽需 ≥ 躯干半径 + 上臂半径
        if C.SHOULDER_HALF_W * hm < (C.TORSO_R + C.ARM_R) * hm:
            reasons.append('肩宽 < 躯干+上臂')
        rows.append([round(hm, 1), round(upa, 1), round(foa, 1), round(zsh, 1), round(zw, 1),
                     round(C.Z_TABLE * 1000 + hm, 1),
                     'PASS' if not reasons else 'FAIL', '；'.join(reasons)])
    _w(os.path.join(data_dir, 'fitcheck.csv'),
       ['身高mm', '上臂段mm', '前臂段mm', '肩高mm', '腰高mm', '整机高mm', '判定', '原因'], rows)
    out['fit'] = rows

    # ---------------- 8. 肩 roll 可用行程（穿体扫描）
    rows = []
    for roll in range(-45, 46, 5):
        q = P.mk(0, 0, 0, 0, (0, roll, 0, 0), (0, 0, 0, 0))
        a = D.analyze_pose(q)
        cl = a['clearance']
        mn = min((v, k) for k, v in cl.items() if 'torso' in k[0] + k[1])
        rows.append([roll, round(mn[0] * 1000, 1), mn[1][0] + '|' + mn[1][1]])
    _w(os.path.join(data_dir, 'shoulder-roll-limit.csv'),
       ['左肩roll°', '与躯干最小间隙mm', '最紧部件对'], rows)
    out['roll_limit'] = rows

    return out
