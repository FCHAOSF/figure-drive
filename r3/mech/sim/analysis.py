"""SIM-M r3 · 分析主流程：姿态 / 轨迹 / 扭矩 / 干涉 / 闭链残差 / 适配 / BOM → data/*.csv"""
import os
import csv
import json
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


def tau_req(tau, j):
    return float(abs(tau[j]) + C.FRIC[j])


def scan_pose(q, unload=None):
    pel, resid, sc, d = K.solve_pelvis(q)
    links = D.build_links(sc, C.H_NOM, C.M_NOM)
    tau = D.torque_static(sc, links, unload=unload)
    req = np.array([tau_req(tau, j) for j in range(C.NJ)])
    # 软限位（身体不计入余量）
    stall = np.array([C.SERVO[j['servo']]['stall'] for j in C.J])
    margin = stall / np.maximum(req, 1e-6)
    cl, caps = K.clearance_matrix(sc)
    env = K.envelope(sc)
    com, mall = D.com_of(links)
    sup = D.support(com, com[2])
    return dict(q=q, pel=pel, resid=resid, tau=tau, req=req, margin=margin, clr=cl,
                caps=caps, env=env, com=com, mass=mall, sup=sup, sc=sc, d=d)


def run(data_dir):
    os.makedirs(data_dir, exist_ok=True)
    out = {}
    H, mf = C.H_NOM, C.M_NOM

    # ---------------- 1 质量 / 静不平衡
    ms = D.split_mass()
    with open(os.path.join(data_dir, 'mass-budget.csv'), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(['项目', '值', '单位', '判据', '判定/说明'])
        wr.writerow(['旋转体质量', round(ms['m_rot'], 3), 'kg', '≤2.0（本版重定义）',
                     f"上肢版 1.71 kg；+{100 * (ms['m_rot'] / 1.708 - 1):.0f}%"])
        wr.writerow(['固定件质量', round(ms['m_fix'], 3), 'kg', '—', '底座 + 配重'])
        wr.writerow(['整机质量', round(ms['m_all'], 3), 'kg', '≤3.2（v2 判据已失效）',
                     f"超 {100 * (ms['m_all'] / 3.2 - 1):.0f}%"])
        wr.writerow(['旋转体质心偏心', round(ms['r_offset'] * 1000, 1), 'mm', '≤15',
                     f"超 {ms['r_offset'] * 1000 / 15:.1f}×"])
        wr.writerow(['倾覆性静不平衡', round(ms['unbalance'], 3), 'N·m', '≤0.25',
                     f"超 {ms['unbalance'] / 0.25:.1f}×（由轴承承担）"])
        wr.writerow(['绕 z 转动惯量', round(ms['Jzz'], 5), 'kg·m²', '—', '自转惯量'])
    out['mass'] = ms

    # 手办分段质量（用于报告）
    mss = C.mass_of(H, mf)
    out['fig_mass'] = mss

    # ---------------- 2 姿态
    pose_rows = []
    pr = []
    for p in P.POSES:
        a = scan_pose(p['q'])
        worst = min(a['clr'].items(), key=lambda x: x[1])
        nviol = sum(1 for v in a['clr'].values() if v < -C.MIN_GAP / 3)
        pr.append(dict(key=p['key'], name=p['name'], note=p['note'], **a))
        pose_rows.append([p['key'], p['name'], p['note']] +
                         [round(v, 1) for v in a['q']] +
                         [round(a['resid'] * 1000, 1), round(a['pel'][2] * 1000, 1),
                          round(a['pel'][1] * 1000, 1),
                          round(worst[1] * 1000, 1), f'{worst[0][0]}|{worst[0][1]}', nviol,
                          round(a['env']['radius'] * 1000, 1),
                          round((a['env']['zmax'] + C.Z_TABLE) * 1000, 1),
                          round(a['com'][0] * 1000, 1), round(a['com'][1] * 1000, 1),
                          round(a['sup']['margin'] * 1000, 1), round(a['sup']['tip_deg'], 1),
                          round(float(np.min(a['margin'])), 2),
                          C.JNAMES[int(np.argmin(a['margin']))]])
    _w(os.path.join(data_dir, 'poses.csv'),
       ['key', '名称', '说明'] + [f'q{i + 1}' for i in range(C.NJ)] +
       ['闭链残差mm', '骨盆dz_mm', '骨盆dy_mm', '最小间隙mm', '最紧部件对', '违规对数',
        '包络半径mm', '整机高mm', 'COMx', 'COMy', '边距mm', '倾覆角deg',
        '最小扭矩余量', '最紧关节'], pose_rows)
    out['poses'] = pr

    rows = []
    for a in pr:
        for (a_, b_), v in sorted(a['clr'].items(), key=lambda x: x[1]):
            if v >= C.MIN_GAP:
                continue
            rows.append([a['key'], a_, b_, round(v * 1000, 1),
                         '穿透' if v < 0 else '贴线(<6mm)'])
    _w(os.path.join(data_dir, 'interference-poses.csv'),
       ['姿态', '部件A', '部件B', '间隙mm', '判定'], rows)

    # ---------------- 3 舞蹈轨迹
    t, Q = P.dance_trajectory(26.0, 100.0)
    tr = D.analyze_traj(Q, 100.0)
    out['dance'] = tr

    rows = []
    for k in range(0, len(t), 2):
        rows.append([round(t[k], 2)] + [round(v, 1) for v in Q[k]] +
                    [round(v, 1) for v in tr['qdot'][k]] +
                    [round(float(x), 4) for x in tr['tau'][k]] +
                    [round(float(x) * 1000, 1) for x in tr['pel'][k, :3]] +
                    [round(float(tr['resid'][k]) * 1000, 2)] +
                    [round(float(x) * 1000, 1) for x in tr['com'][k]])
    _w(os.path.join(data_dir, 'dance-traj.csv'),
       ['t'] + [f'q{i + 1}' for i in range(C.NJ)] + [f'qd{i + 1}' for i in range(C.NJ)] +
       [f'tau{i + 1}' for i in range(C.NJ)] +
       ['peldx_mm', 'peldy_mm', 'peldz_mm', '闭链残差mm', 'comx', 'comy', 'comz'], rows)

    # ---------------- 4 扭矩预算
    rows = []
    for jj in range(C.NJ):
        jd = C.J[jj]
        tmax = float(np.max(np.abs(tr['tau'][:, jj])))
        stall = C.SERVO[jd['servo']]['stall']
        req = tmax + C.FRIC[jj]
        margin = stall / req
        vpk = float(np.max(np.abs(tr['qdot'][:, jj])))
        rows.append([jj, C.JNAMES[jj], jd['servo'], stall, round(tmax, 4), C.FRIC[jj],
                     round(req, 4), round(margin, 2), round(vpk, 1), jd['vmax'],
                     round(vpk / jd['vmax'], 2),
                     'OK' if margin >= 1.5 else ('贴线' if margin >= 1.2 else '不足')])
    _w(os.path.join(data_dir, 'torque-budget.csv'),
       ['#', '关节', '舵机', '堵转N·m', '动力学峰值N·m', '摩擦N·m', '需求N·m', '余量×',
        '峰值速度°/s', 'vmax°/s', '速度占用', '判定'], rows)
    out['tau_budget'] = rows

    # ---------------- 5 干涉（舞蹈全程）
    def scan_dance(step=5):
        worst_hist, pair_min = [], {}
        npen = ntight = ntot = 0
        for k in range(0, len(t), step):
            sc = K.fk(Q[k], H, pel=tr['pel'][k])
            cl, _ = K.clearance_matrix(sc)
            mn, mk = min((v, kk) for kk, v in cl.items())
            worst_hist.append((t[k], mn, mk))
            ntot += 1
            if mn < 0:
                npen += 1
            elif mn < C.MIN_GAP:
                ntight += 1
            for kk, v in cl.items():
                if kk not in pair_min or v < pair_min[kk][0]:
                    pair_min[kk] = (v, t[k])
        return worst_hist, pair_min, dict(npen=npen, ntight=ntight, ntot=ntot)

    wh, pm, stat = scan_dance()
    out['clr_hist'] = wh
    out['dance_stat'] = stat
    rows = []
    for (a_, b_), (v, tt) in sorted(pm.items(), key=lambda x: x[1][0])[:18]:
        rows.append([a_, b_, round(v * 1000, 1), round(tt, 2),
                     '穿透' if v < 0 else ('贴线' if v < C.MIN_GAP else 'OK')])
    _w(os.path.join(data_dir, 'interference-dance.csv'),
       ['部件A', '部件B', '最小间隙mm', '出现时刻s', '判定'], rows)

    # ---------------- 6 包络 / 整机高
    rads, zs = [], []
    for k in range(0, len(t), 20):
        sc = K.fk(Q[k], H, pel=tr['pel'][k])
        e = K.envelope(sc)
        rads.append(e['radius'])
        zs.append(e['zmax'] + C.Z_TABLE)
    out['env_dance'] = dict(rad=np.array(rads), z=np.array(zs))
    rows = [['舞蹈全程', round(max(rads) * 1000, 1), round(max(zs) * 1000, 1),
             round(max(rads) * 2000, 1), round(max(zs) * 1000, 1),
             round(float(np.max(np.hypot(tr['com'][:, 0], tr['com'][:, 1]))) * 1000, 1)]]
    for a in pr:
        rows.append([a['key'], round(a['env']['radius'] * 1000, 1),
                     round((a['env']['zmax'] + C.Z_TABLE) * 1000, 1),
                     round(a['env']['radius'] * 2000, 1),
                     round((a['env']['zmax'] + C.Z_TABLE) * 1000, 1),
                     round(float(np.hypot(a['com'][0], a['com'][1])) * 1000, 1)])
    _w(os.path.join(data_dir, 'envelope.csv'),
       ['工况', '最大半径mm', '最高点mm', '扫掠直径mm', '整机高mm', 'COM偏移mm'], rows)

    # ---------------- 7 闭链残差与浮动行程需求
    resid = tr['resid'] * 1000
    rows = [
        ['闭链残差 p95', round(float(np.percentile(resid, 95)), 2), 'mm', '≤3（脚垫可吸收）',
         'PASS' if np.percentile(resid, 95) <= 3 else 'FAIL'],
        ['闭链残差 max', round(float(resid.max()), 2), 'mm', '≤4',
         'PASS' if resid.max() <= 4 else 'FAIL'],
        ['骨盆 z 行程需求', round(float(np.ptp(tr['pel'][:, 2])) * 1000, 1), 'mm',
         f'≤{C.FLOAT_Z * 2000:.0f}（±{C.FLOAT_Z * 1000:.0f}）',
         'PASS' if np.ptp(tr['pel'][:, 2]) <= 2 * C.FLOAT_Z else 'FAIL'],
        ['骨盆 y 行程需求', round(float(np.ptp(tr['pel'][:, 1])) * 1000, 1), 'mm',
         f'≤{C.FLOAT_XY * 2000:.0f}', 'PASS' if np.ptp(tr['pel'][:, 1]) <= 2 * C.FLOAT_XY else 'FAIL'],
        ['骨盆 x 行程需求', round(float(np.ptp(tr['pel'][:, 0])) * 1000, 1), 'mm',
         f'≤{C.FLOAT_XY * 2000:.0f}', 'PASS' if np.ptp(tr['pel'][:, 0]) <= 2 * C.FLOAT_XY else 'FAIL'],
        ['骨盆 pitch 需求', round(float(np.ptp(tr['pel'][:, 3])) * 180 / np.pi, 1), 'deg',
         f'≤{2 * C.FLOAT_PITCH:.0f}', 'PASS' if np.ptp(tr['pel'][:, 3]) * 180 / np.pi <= 2 * C.FLOAT_PITCH else 'FAIL'],
        ['骨盆 roll 需求', round(float(np.ptp(tr['pel'][:, 4])) * 180 / np.pi, 1), 'deg',
         f'≤{2 * C.FLOAT_PITCH:.0f}', 'PASS' if np.ptp(tr['pel'][:, 4]) * 180 / np.pi <= 2 * C.FLOAT_PITCH else 'FAIL'],
    ]
    _w(os.path.join(data_dir, 'compliance.csv'),
       ['项', '值', '单位', '判据', '判定'], rows)
    out['compliance'] = rows

    # ---------------- 8 蹲深-浮动行程图
    rows = []
    for hp in range(0, 91, 10):
        for kn in range(0, 116, 10):
            q = P.mk(0, 0, 0, 0, (0, 10, 8, 20, 0), (0, 10, 8, 20, 0),
                     (0, hp, 0, kn), (0, hp, 0, kn))
            pel, r, sc, _ = K.solve_pelvis(q)
            rows.append([hp, kn, round(float(pel[2]) * 1000, 1), round(float(pel[1]) * 1000, 1),
                         round(r * 1000, 1), round(P.ankle_of(hp, kn), 1)])
    _w(os.path.join(data_dir, 'squat-map.csv'),
       ['髋屈°', '膝屈°', '骨盆降mm', '骨盆后移mm', '闭链残差mm', '踝角°'], rows)

    # ---------------- 9 线缆
    cab = D.cable_analysis()
    rows = [[c['j'], c['name'], c['chain'], round(c['range'], 0), round(c['slack_mm'], 2),
             round(c['bend_r_mm'], 1), 'OK' if c['ok_bend'] else '弯曲半径不足'] for c in cab]
    _w(os.path.join(data_dir, 'cable.csv'),
       ['#', '关节', '链', '行程°', '跨关节长度变化mm', '服务环半径mm', '判定'], rows)
    out['cable'] = cab
    slack_sum = {}
    for c in cab:
        slack_sum[c['chain']] = slack_sum.get(c['chain'], 0) + c['slack_mm']
    out['cable_slack'] = slack_sum

    # ---------------- 10 适配区间
    rows = []
    for Hm in np.arange(0.185, 0.2451, 0.001):
        gm = C.link_geometry(Hm)
        upa, foa = gm['l_upper'] * 1000, gm['l_fore'] * 1000
        thg, shg = gm['l_thigh'] * 1000, gm['l_shank'] * 1000
        zsh = gm['z_shoulder'] * 1000
        reasons = []
        if upa < 35:
            reasons.append(f'上臂段 {upa:.1f}<35')
        if foa < 28:
            reasons.append(f'前臂段 {foa:.1f}<28')
        if not (140 <= zsh <= 190):
            reasons.append(f'肩高 {zsh:.0f} 超横梁 140–190')
        if thg < 38:
            reasons.append(f'大腿段 {thg:.1f}<38（髋簇22+膝模块10+余量6）')
        if shg < 36:
            reasons.append(f'小腿段 {shg:.1f}<36（膝模块10+踝舵机上移22+余量4）')
        if gm['foot_heel'] + gm['foot_toe'] < 0.028:
            reasons.append('脚长 <28（脚垫 26 装不下）')
        if C.TT_D / 2 < (gm['hip_half'] + 0.030):
            reasons.append('转台盘 Ø200 容不下站姿')
        rows.append([round(Hm * 1000, 1), round(upa, 1), round(foa, 1), round(thg, 1),
                     round(shg, 1), round(zsh, 1),
                     'PASS' if not reasons else 'FAIL', '；'.join(reasons)])
    _w(os.path.join(data_dir, 'fitcheck.csv'),
       ['身高mm', '上臂段mm', '前臂段mm', '大腿段mm', '小腿段mm', '肩高mm', '判定', '原因'], rows)
    out['fit'] = rows

    # ---------------- 11 模块 / BOM / 接口
    _w(os.path.join(data_dir, 'modules.csv'),
       ['编号', '模块', '数量', '覆盖关节', '包络mm', '质量g', '工艺', '打印h', '成本¥', '接口', '快换方式'],
       [list(m) for m in C.MODULES])
    _w(os.path.join(data_dir, 'interfaces.csv'),
       ['接口', '名称', '连接', '形式', '重复定位', '版本'],
       [list(m) for m in C.IFACES])
    bom_total = sum(b[2] for b in C.BOM)
    _w(os.path.join(data_dir, 'bom.csv'), ['科目', '明细', '金额¥'],
       [list(b) for b in C.BOM] + [['合计', '全身版主机（含 1 套适配件）', bom_total]])
    bom_upper = sum(b[2] for b in C.BOM_UPPER)
    _w(os.path.join(data_dir, 'bom-compare.csv'), ['版本', 'DOF', '执行器', 'BOM¥', '整机kg', '零件数', '装配工时h'],
       [['上肢版（r2 定稿）', 13, 'SCS0009×10+SCS15×2+STS3215×1', bom_upper, 3.11, 48, 3.5],
        ['全身版（本版）', 25, 'SCS0009×22+SCS15×2+STS3215×1', bom_total,
         round(ms['m_all'], 2), 96, 9.5]])
    out['bom'] = dict(total=bom_total, upper=bom_upper)

    # ---------------- 12 卸载比敏感性
    rows = []
    for eta in (0.0, 0.3, 0.6, 0.9, 1.0):
        a = scan_pose(P.POSES[2]['q'], unload=eta)
        knee = max(a['req'][18], a['req'][23])
        hip = max(a['req'][16], a['req'][21])
        ank = max(a['req'][19], a['req'][24])
        rows.append([eta, round(hip, 3), round(knee, 3), round(ank, 3),
                     round(0.15 / hip, 2), round(0.15 / knee, 2),
                     'OK' if min(0.15 / hip, 0.15 / knee) >= 1.5 else '需换型/降蹲深'])
    _w(os.path.join(data_dir, 'unload-sensitivity.csv'),
       ['卸载比η', '髋pitch需求N·m', '膝需求N·m', '踝需求N·m',
        '髋余量×', '膝余量×', '判定'], rows)
    out['unload'] = rows

    # ---------------- 13 公转预留
    e = 0.050
    m_rot = ms['m_rot']
    rows = [
        ['偏心距 e', 50, 'mm', '决定公转表现力'],
        ['公转扫掠直径', round((ms['r_offset'] + e) * 2000, 1), 'mm', '需 ≤ 底座边长 280'],
        ['包络（含公转）', round((ms['r_offset'] + e) * 2000 + 40, 1), 'mm', '超 400×400 判据'],
        ['公转层倾覆力矩', round(m_rot * C.G * e, 2), 'N·m', '轴承按 3× 选型'],
        ['整机增高', 38, 'mm', '第二层转台厚度'],
        ['第二转台扭矩', round(m_rot * C.G * 0.0 + m_rot * (e ** 2 + 0.01) * 20 / 10, 3), 'N·m',
         'α=20 rad/s² 估算'],
        ['需新增节点', 1, '个', 'J.BASE.ORBIT（ID 26）'],
        ['跨第二回转界面', 5, '线', '12V/GND + 3 芯舵机，第二组回环'],
    ]
    _w(os.path.join(data_dir, 'orbit-provision.csv'), ['项', '值', '单位', '说明'], rows)
    out['orbit'] = rows

    return out
