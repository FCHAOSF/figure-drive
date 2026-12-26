"""SIM-M · 出图"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
from matplotlib.lines import Line2D
from . import config as C
from . import dynamics as D
from . import poses as P
from . import render as R

plt.rcParams.update({
    'figure.facecolor': 'white', 'axes.facecolor': 'white',
    'axes.edgecolor': '#cfd8dc', 'axes.labelcolor': '#37474f',
    'xtick.color': '#546e7a', 'ytick.color': '#546e7a',
    'font.size': 8.5, 'axes.titlesize': 9.5, 'axes.grid': True,
    'grid.color': '#eceff1', 'grid.linewidth': 0.6,
    'legend.frameon': False, 'legend.fontsize': 7.5,
})
CB = ['#0b5c8a', '#c62828', '#1c6b3c', '#d99a1a', '#6a1b9a', '#00838f',
      '#ef6c00', '#546e7a', '#2e7d32', '#ad1457', '#4527a0', '#00695c', '#37474f']


def _save(fig, path):
    fig.savefig(path, dpi=150, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('  ->', os.path.basename(path))


# ---------------------------------------------------------------- 1 姿态
def fig_poses(pr, path):
    fig, axs = plt.subplots(1, 5, figsize=(15.5, 4.0))
    for ax, r in zip(axs, pr):
        sc = r['sc']
        sc['caps'] = r['caps']
        sc['com'] = r['com']
        cam = R.Cam(yaw=-38, pitch=15, scale=880, center=(0, 0, 0.215))
        s = R.Scene(ax, cam)
        R.draw_machine(s, sc)
        s.flush()
        R.style_axes(ax, (-205, 205), (-200, 232))
        ax.set_title(f"{r['key']}　{r['name'].split('（')[0]}", fontsize=8.6, pad=3)
        tag = 'OK' if r['min_clr'] >= C.MIN_GAP else ('违规' if r['min_clr'] < 0 else '贴线')
        col = '#1c6b3c' if tag == 'OK' else ('#c62828' if tag == '违规' else '#d99a1a')
        ax.text(0.5, 0.985, f"最小间隙 {r['min_clr']*1000:+.1f} mm · {tag}",
                transform=ax.transAxes, ha='center', va='top', fontsize=7.8, color=col)
    fig.suptitle('图 1　5 个典型姿态（红色 + = 整机重心在台面的投影；深色方块 = 外骨骼舵机）',
                 fontsize=10.5, y=1.01)
    _save(fig, path)


# ---------------------------------------------------------------- 2 关节轨迹
def fig_joint_traj(d, path):
    t, Q, qd = d['t'], d['Q'], d['qdot']
    fig, axs = plt.subplots(2, 1, figsize=(10.5, 6.6), sharex=True)
    grp = [('腰/头', [0, 1, 2, 3]), ('左臂', [4, 5, 6, 7]),
           ('右臂', [8, 9, 10, 11]), ('转台', [12])]
    for gi, (nm, idx) in enumerate(grp):
        for k, j in enumerate(idx):
            c = CB[gi * 2 + (k % 2)]
            axs[0].plot(t, Q[:, j], lw=1.1, color=c, label=C.JOINT_NAMES[j].replace('J.', ''))
            axs[1].plot(t, qd[:, j], lw=0.9, color=c, alpha=0.85)
    for ax, lab in ((axs[0], '角度 (°)'), (axs[1], '角速度 (°/s)')):
        ax.set_ylabel(lab)
        for tt, nm in P.dance_events():
            ax.axvline(tt, color='#b0bec5', lw=0.7, ls=':')
    axs[0].legend(ncol=5, loc='upper center', bbox_to_anchor=(0.5, 1.16))
    for r, nm in ((0, 'A 律动'), (1, 'B 挥手'), (2, 'C 转身'), (3, 'D 抱胸'), (4, 'E 侧身'), (5, 'F 定格')):
        pass
    ymax = np.abs(qd).max()
    axs[1].axhline(180, color='#c62828', ls='--', lw=0.7)
    axs[1].text(0.2, 182, '肩/腰/转台 vmax 180°/s', color='#c62828', fontsize=7)
    axs[1].axhline(240, color='#c62828', ls='--', lw=0.7)
    axs[1].text(0.2, 242, '肘/腕/头 vmax 240°/s', color='#c62828', fontsize=7)
    axs[1].set_xlabel('时间 (s)')
    for i, (tt, nm) in enumerate(P.dance_events()):
        axs[1].text(tt + 0.1, -215 if i % 2 == 0 else -248, nm.split('（')[0], fontsize=7,
                    color='#546e7a', ha='left')
    axs[1].set_ylim(-275, 275)
    fig.suptitle('图 2　20 s / 100 BPM 舞蹈：13 关节角度与角速度（峰值占用 ≤0.82 vmax，全部在限内）',
                 fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 3 扭矩曲线
def fig_torque(d, path):
    t, tau = d['t'], d['tau']
    top_idx, bot_idx = [0, 1, 2, 3, 12], [4, 5, 6, 7, 8, 9, 10, 11]
    fig, axs = plt.subplots(2, 1, figsize=(12.4, 6.0), sharex=True)
    for j in top_idx:
        req = np.abs(tau[:, j]) + C.JOINTS[j]['fric']
        axs[0].plot(t, req, lw=1.1, color=CB[j], label=C.JOINT_NAMES[j].replace('J.', ''))
    for j in bot_idx:
        req = np.abs(tau[:, j]) + C.JOINTS[j]['fric']
        axs[1].plot(t, req, lw=1.0, color=CB[j], label=C.JOINT_NAMES[j].replace('J.', ''))
    for ax in axs:
        ax.axhline(0.15, color='#c62828', ls='--', lw=0.9)
        for tt, nm in P.dance_events():
            ax.axvline(tt, color='#b0bec5', lw=0.7, ls=':')
    axs[0].text(19.9, 0.157, '手办保护绝对上限 0.15 N·m (REQ Δ-12)', color='#c62828', fontsize=7, ha='right')
    axs[0].text(19.9, 0.245, '腰轴需求仅 0.10–0.16 N·m，SCS15 堵转 1.5 N·m → 大 10×',
                fontsize=7, color='#546e7a', ha='right')
    axs[0].set_ylabel('腰 / 头 / 转台 需求扭矩 (N·m)')
    axs[0].set_ylim(0, 0.30)
    axs[1].set_ylabel('臂 / 腕 需求扭矩 (N·m)')
    axs[1].set_ylim(0, 0.20)
    axs[1].set_xlabel('时间 (s)')
    axs[1].text(19.9, 0.168, 'SCS0009 堵转 0.15：肩 pitch 峰值 0.112 = 75% 堵转',
                color='#c62828', fontsize=7, ha='right')
    axs[0].legend(ncol=1, loc='upper left', bbox_to_anchor=(1.005, 1.02), fontsize=7.2)
    axs[1].legend(ncol=1, loc='upper left', bbox_to_anchor=(1.005, 1.02), fontsize=7.2)
    fig.suptitle('图 3　需求扭矩曲线 = |重力+惯性| + 关节摩擦（手办固有 30 mN·m + 阻尼套件中值）',
                 fontsize=10.5, y=1.02)
    _save(fig, path)


# ---------------------------------------------------------------- 4 扭矩预算
def fig_torque_budget(bud, path):
    fig, ax = plt.subplots(figsize=(9.6, 4.4))
    names = [b[1].replace('J.', '') for b in bud]
    req = [b[6] for b in bud]
    stall = [b[3] for b in bud]
    y = np.arange(len(bud))[::-1]
    ax.barh(y, req, color='#0b5c8a', height=0.6, label='需求扭矩')
    for yi, b in zip(y, bud):
        m = b[7]
        col = '#1c6b3c' if m >= 1.5 else ('#d99a1a' if m >= 1.2 else '#c62828')
        ax.text(b[6] + 0.02, yi, f"{b[6]:.3f} N·m　余量 {m:.2f}×　{b[11]}",
                va='center', fontsize=7.5, color=col)
    ax.set_yticks(y)
    ax.set_yticklabels(names, fontsize=8)
    ax.set_xlim(0, 0.55)
    ax.set_xlabel('扭矩 (N·m)')
    ax.axvline(0.15, color='#c62828', ls='--', lw=0.9)
    ax.text(0.152, len(bud) - 0.4, '手办保护绝对上限 0.15 N·m (REQ Δ-12)', color='#c62828', fontsize=7)
    ax.set_title('图 4　逐关节扭矩预算：只有肩 pitch 落在 1.2–1.5× 的"贴线"区', fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 5 重心与支撑
def fig_com(d, pr, path, mass=None):
    t = d['t']
    com = d['com']
    fig = plt.figure(figsize=(11, 4.6))
    ax1 = fig.add_subplot(1, 2, 1)
    ax1.plot(com[:, 0] * 1000, com[:, 1] * 1000, lw=1.0, color='#0b5c8a', label='舞蹈 20 s 重心轨迹')
    ax1.plot(com[0, 0] * 1000, com[0, 1] * 1000, 'o', ms=4, color='#c62828')
    for r in pr:
        ax1.plot(r['com'][0] * 1000, r['com'][1] * 1000, 's', ms=4, color='#d99a1a')
        ax1.annotate(r['key'], (r['com'][0] * 1000, r['com'][1] * 1000),
                     textcoords='offset points', xytext=(4, 3), fontsize=7, color='#8a4b00')
    ax1.add_patch(Circle((0, 0), 15, fill=False, ec='#c62828', ls='--', lw=1.0))
    ax1.plot([0], [0], '+', color='#c62828', ms=8)
    ax1.set_xlim(-55, 55)
    ax1.set_ylim(-55, 15)
    ax1.set_aspect('equal')
    ax1.set_xlabel('x (mm) 左右')
    ax1.set_ylabel('y (mm) 前后')
    ax1.set_title('俯视（放大）：重心投影全部落在虚线 R=15 mm 之外', fontsize=9)
    ax1.legend(loc='upper left', fontsize=7)
    ax1.text(-52, -52, '支撑多边形为 280×280（半宽 140 mm，远在图外）\n'
                       '重心距最近支撑边 105.9 mm，倾覆角 28.8° ≥ 20° ✓',
             fontsize=7.2, color='#37474f', va='bottom')

    ax2 = fig.add_subplot(1, 2, 2)
    k = (mass['m_all'] / mass['m_rot']) if mass else 1.819
    off = np.hypot(com[:, 0], com[:, 1]) * 1000 * k
    ax2.plot(t, off, lw=1.0, color='#0b5c8a')
    ax2.axhline(15, color='#c62828', ls='--', lw=0.9)
    ax2.text(0.3, 16, 'R-TUR-06 允许偏心 ≤15 mm', color='#c62828', fontsize=7)
    ax2.set_xlabel('时间 (s)')
    ax2.set_ylabel('旋转体质心偏心 (mm)')
    ax2.set_title(f'旋转体质心偏心随姿态在 {off.min():.1f}–{off.max():.1f} mm 间变化'
                  '（固定配重块无法全程压到 15 mm）', fontsize=9)
    ax2.set_ylim(0, 75)
    fig.suptitle('图 5　整机重心与支撑边界', fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 6 干涉
def fig_interference(d, out, path):
    h = out['clr_hist']
    ts = np.array([x[0] for x in h])
    v = np.array([x[1] for x in h]) * 1000
    fig = plt.figure(figsize=(11.5, 4.6))
    ax1 = fig.add_subplot(1, 2, 1)
    ax1.plot(ts, v, lw=1.0, color='#0b5c8a')
    ax1.axhline(0, color='#c62828', lw=1.0)
    ax1.axhline(6, color='#d99a1a', ls='--', lw=0.9)
    ax1.fill_between(ts, -15, 0, color='#c62828', alpha=0.10)
    ax1.fill_between(ts, 0, 6, color='#d99a1a', alpha=0.10)
    ax1.text(0.3, -13, '穿透区', color='#c62828', fontsize=8)
    ax1.text(0.3, 6.6, '贴线区（0–6 mm，PLAN §2.3 要求 ≥6）', color='#8a4b00', fontsize=7.5)
    ax1.set_ylim(-16, 14)
    ax1.set_xlabel('时间 (s)')
    ax1.set_ylabel('全程最小表面间隙 (mm)')
    ax1.set_title('v1 原始设计：30% 帧穿透，最深 −12.5 mm', fontsize=9)
    for tt, nm in P.dance_events():
        ax1.axvline(tt, color='#b0bec5', lw=0.7, ls=':')

    ax2 = fig.add_subplot(1, 2, 2)
    import csv
    rows = list(csv.reader(open(os.path.join(out['data_dir'], 'revision-compare.csv'),
                                encoding='utf-8')))[1:]
    labels = ['穿透帧\n占比', '贴线帧\n占比', '全程最小\n间隙(mm)']
    x = np.arange(3)
    w = 0.36
    for i, r in enumerate(rows):
        vals = [float(r[1].strip('%')), float(r[2].strip('%')), float(r[3])]
        ax2.bar(x + (i - 0.5) * w, vals, w, label=r[0],
                color=['#c62828', '#1c6b3c'][i])
        for xi, vv in zip(x + (i - 0.5) * w, vals):
            ax2.text(xi, vv + 1.2, f'{vv:g}', ha='center', fontsize=7.5)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=8)
    ax2.set_title('第 2 轮改型后（M1–M4）：穿透 30%→0%，最小间隙 −12.5→+3.6 mm', fontsize=9)
    ax2.legend()
    ax2.set_ylim(0, 78)
    fig.suptitle('图 6　干涉检查：最小间隙随时间（左）与两轮迭代对比（右）', fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 7 包络
def fig_envelope(out, path):
    fig = plt.figure(figsize=(10.6, 4.6))
    ax1 = fig.add_subplot(1, 2, 1)
    th = np.linspace(0, 2 * np.pi, 200)
    for rr, col, lab in ((C.SWEEP_R_MAX, '#1c6b3c', 'R190 旋转扫掠上限'),
                         (C.ENVELOPE_MAX / 2, '#c62828', '400×400 包络上限 (半宽 200)')):
        ax1.plot(rr * 1000 * np.cos(th), rr * 1000 * np.sin(th), '--', lw=1.0, color=col, label=lab)
    rads = out['env_dance']['rad']
    rmax = float(np.max(rads))
    ax1.fill(rmax * 1000 * np.cos(th), rmax * 1000 * np.sin(th), color='#0b5c8a', alpha=0.12)
    ax1.plot(rmax * 1000 * np.cos(th), rmax * 1000 * np.sin(th), lw=1.0, color='#0b5c8a',
             label=f'旋转体扫掠 R{rmax*1000:.0f}')
    ax1.add_patch(Rectangle((-140, -140), 280, 280, fill=False, ec='#37474f', lw=1.2))
    ax1.plot([0], [0], '+', color='#c62828', ms=8)
    ax1.set_aspect('equal')
    ax1.set_xlabel('x (mm)')
    ax1.set_ylabel('y (mm)')
    ax1.legend(loc='upper right', fontsize=7)
    ax1.set_title(f'俯视包络：旋转体最大半径 {max(rads)*1000:.0f} mm（限 190）', fontsize=9)

    ax2 = fig.add_subplot(1, 2, 2)
    from . import kinematics as K
    Q = out['dance']['Q']
    hz, hand_z, col_z = [], [], []
    for k in range(0, len(Q), 10):
        sc = K.fk(Q[k])
        hz.append(sc['P']['head_top'][2] * 1000)
        hand_z.append(max(sc['P']['hand_L'][2], sc['P']['hand_R'][2]) * 1000)
        col_z.append((C.Z_TABLE + C.COLUMN_TOP + C.COLUMN_W / 2) * 1000)
    t = np.arange(len(hz)) * 0.1
    ax2.plot(t, hz, lw=1.1, color='#0b5c8a', label='手办头顶')
    ax2.plot(t, hand_z, lw=1.1, color='#f0a030', label='手最高点（抬臂）')
    ax2.plot(t, col_z, lw=1.1, color='#546e7a', ls='--', label='立柱顶（结构）')
    ax2.axhline(C.HEIGHT_MAX * 1000, color='#c62828', ls='-', lw=1.0)
    ax2.text(0.2, C.HEIGHT_MAX * 1000 + 4, '整机高上限 450 (REQ R-PERF-03)', color='#c62828', fontsize=7)
    ax2.set_ylim(250, 470)
    ax2.set_xlabel('时间 (s)')
    ax2.set_ylabel('高度 (mm，含台面 180)')
    ax2.legend(loc='center right', fontsize=7)
    ax2.set_title(f'立柱顶 {max(col_z):.0f} mm 为最高结构件；手办最高 {max(hz):.0f}，'
                  f'抬臂最高 {max(hand_z):.0f}', fontsize=9)
    fig.suptitle('图 7　运动包络', fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 8 适配区间
def fig_fitcheck(out, path):
    rows = out['fit']
    H = np.array([float(r[0]) for r in rows])
    upa = np.array([float(r[1]) for r in rows])
    foa = np.array([float(r[2]) for r in rows])
    ok = np.array([r[6] == 'PASS' for r in rows])
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw=dict(width_ratios=[1.15, 1]))
    ax = axs[0]
    ax.plot(H, upa, lw=1.4, color='#0b5c8a', label='上臂段长 0.186H')
    ax.plot(H, foa, lw=1.4, color='#c62828', label='前臂段长 0.146H')
    ax.axhline(35, color='#0b5c8a', ls='--', lw=0.9)
    ax.axhline(28, color='#c62828', ls='--', lw=0.9)
    ax.axvspan(H[ok].min(), H[ok].max(), color='#1c6b3c', alpha=0.10)
    ax.text(200, 40, 'R-FIG-04 ≥35', color='#0b5c8a', fontsize=7)
    ax.text(200, 26.6, 'R-FIG-05 ≥28', color='#c62828', fontsize=7)
    ax.axvline(190, color='#546e7a', ls=':', lw=1.0)
    ax.axvline(230, color='#546e7a', ls=':', lw=1.0)
    ax.text(190.4, 42.5, '文件下限 190', fontsize=7, color='#37474f')
    ax.text(230.4, 42.5, '文件上限 230', fontsize=7, color='#37474f')
    ax.set_xlabel('手办身高 H (mm)')
    ax.set_ylabel('段长 (mm)')
    ax.set_ylim(24, 46)
    ax.legend(loc='lower right')
    ax.set_title(f'段长约束：实际可用区间 {H[ok].min():.0f}–{H[ok].max():.0f} mm', fontsize=9)

    ax2 = axs[1]
    for i, r in enumerate(rows):
        c = '#1c6b3c' if r[6] == 'PASS' else '#c62828'
        ax2.barh(0, 1, left=r[0], height=0.5, color=c, alpha=0.75)
    ax2.set_yticks([])
    ax2.set_xlabel('手办身高 (mm)')
    ax2.set_xlim(H.min() - 1, H.max() + 1)
    ax2.set_ylim(-1, 1)
    ax2.grid(False)
    fails = [r for r in rows if r[6] == 'FAIL']
    lo = [r for r in fails if float(r[0]) < 192]
    hi = [r for r in fails if float(r[0]) > 232]
    ax2.annotate(f'{lo[0][0]:.0f}–191\n前臂段 <28 mm\n（R-FIG-05 不满足）',
                 xy=(float(lo[-1][0]), 0.28), xytext=(187, 0.62), fontsize=7.2,
                 color='#c62828', ha='left',
                 arrowprops=dict(arrowstyle='->', color='#c62828', lw=0.8))
    ax2.annotate(f'233–{hi[-1][0]:.0f}\n肩高 >横梁行程 190 mm',
                 xy=(float(hi[0][0]), -0.28), xytext=(212, -0.66), fontsize=7.2,
                 color='#c62828', ha='left',
                 arrowprops=dict(arrowstyle='->', color='#c62828', lw=0.8))
    ax2.set_title('逐 1 mm 扫描：绿=可装，红=装不下', fontsize=9)
    fig.suptitle('图 8　1/10 手办 190–230 mm 适配区间校核（实测可用 192–232 mm）', fontsize=10.5)
    _save(fig, path)


# ---------------------------------------------------------------- 9 肩 roll
def fig_roll(out, path):
    rows = out['roll_limit']
    a = np.array([float(r[0]) for r in rows])
    v = np.array([float(r[1]) for r in rows])
    fig, ax = plt.subplots(figsize=(7.2, 3.4))
    ax.plot(a, v, '-o', ms=3, lw=1.3, color='#0b5c8a')
    ax.axhline(0, color='#c62828', lw=1.0)
    ax.axhline(6, color='#d99a1a', ls='--', lw=0.9)
    ax.axvspan(-45, -5, color='#c62828', alpha=0.07)
    ax.text(-43, -17, '标称 ±45° 中，负向 40° 不可用\n（上臂穿入躯干）', fontsize=8, color='#c62828')
    ax.text(-42, 7, '≥6 mm 设计准则', fontsize=7.5, color='#8a4b00')
    ax.set_xlabel('左肩 roll (°)，负值=内收')
    ax.set_ylabel('上臂/前臂与躯干的最小间隙 (mm)')
    ax.set_title('图 9　肩 roll 内收行程的可用边界：−5° 以后即穿体', fontsize=10)
    _save(fig, path)
