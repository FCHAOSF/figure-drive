"""SIM-M r3 · 出图"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from . import config as C
from . import kinematics as K
from . import render as R

matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False
INK, MUT, ACC, WARN, BAD = '#1b2227', '#5d6a73', '#0b5c8a', '#d9901a', '#b3261e'


def _save(fig, path):
    fig.savefig(path, dpi=135, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('  ->', path.split('/')[-1])


def fig_poses(pr, path):
    n = len(pr)
    fig, axes = plt.subplots(3, 3, figsize=(10.8, 10.2), gridspec_kw=dict(hspace=0.06))
    for ax, a in zip(axes.ravel(), pr):
        sc = a['sc']
        sc['caps'] = a['caps']
        sc['com'] = a['com']
        cam = R.Cam(yaw=-32, pitch=11, scale=900, center=(0, 0, 0.200))
        s = R.Scene(ax, cam)
        R.draw_machine(s, sc, show_com=False)
        s.flush()
        R.style_axes(ax, (-162, 162), (-182, 216))
        w = min(a['clr'].items(), key=lambda x: x[1])
        ax.set_title(f"{a['key']} {a['name']}", fontsize=9.5, pad=2)
        ax.text(0.015, 0.985, f"最小间隙 {w[1] * 1000:+.1f} mm\n{w[0][0]} ↔ {w[0][1]}\n"
                f"闭链残差 {a['resid'] * 1000:.1f} mm",
                transform=ax.transAxes, fontsize=6.8, va='top',
                color=BAD if w[1] < -0.002 else MUT,
                bbox=dict(fc='white', ec='none', alpha=0.8, pad=1.5))
    fig.suptitle('9 个典型姿态：最小间隙 / 闭链残差（v2 改型后）', fontsize=12, y=0.995)
    _save(fig, path)


def _grid_traj(d, path, key, title, unit, group_col=None):
    t, Q = d['t'], d[key]
    groups = [('腰/头', [1, 2, 3, 4]), ('左臂', list(range(5, 10))), ('右臂', list(range(10, 15))),
              ('左腿', list(range(15, 20))), ('右腿', list(range(20, 25)))]
    fig, axes = plt.subplots(3, 2, figsize=(11.2, 8.2), sharex=True)
    axes = axes.ravel()
    for gi, (nm, idx) in enumerate(groups):
        ax = axes[gi]
        for j in idx:
            ax.plot(t, Q[:, j], lw=1.1, label=C.JNAMES[j])
        ax.set_title(f'{nm}（{unit}）', fontsize=9.5)
        ax.grid(alpha=0.25, lw=0.5)
        ax.legend(fontsize=6.5, ncol=2, loc='lower right', frameon=False)
        ax.tick_params(labelsize=7)
    ax = axes[5]
    ax.plot(t, Q[:, 0], lw=1.4, color=ACC)
    ax.set_title('自转 J.BASE.YAW（deg）', fontsize=9.5)
    ax.grid(alpha=0.25, lw=0.5); ax.tick_params(labelsize=7)
    for a in axes[4:]:
        a.set_xlabel('t (s)', fontsize=8)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    _save(fig, path)


def fig_traj(d, path):
    _grid_traj(d, path, 'Q', '26 s 舞蹈 · 25 关节角度轨迹（PCHIP 插值 + 耦合软限位）', 'deg')


def fig_torque(d, path):
    _grid_traj(d, path, 'tau', '26 s 舞蹈 · 25 关节动力学扭矩（雅可比转置 + 闭链载荷）', 'N·m')


def fig_budget(rows, path):
    fig, ax = plt.subplots(figsize=(10.6, 5.4))
    names = [r[1] for r in rows]
    req = np.array([r[6] for r in rows])
    marg = np.array([r[7] for r in rows])
    y = np.arange(len(rows))[::-1]
    cols = [BAD if m < 1.2 else (WARN if m < 1.5 else '#2e7d52') for m in marg]
    ax.barh(y, req, color=cols, height=0.68)
    ax.axvline(0.15, color=BAD, ls='--', lw=1.2)
    ax.text(0.152, len(rows) - 1.2, 'SCS0009 堵转 0.15 N·m', color=BAD, fontsize=8, rotation=0)
    for i, (r, yy) in enumerate(zip(rows, y)):
        ax.text(r[6] + 0.004, yy, f'{r[7]:.2f}×', va='center', fontsize=7.4,
                color=BAD if r[7] < 1.2 else MUT)
    ax.set_yticks(y); ax.set_yticklabels(names, fontsize=7.6)
    ax.set_xlabel('需求扭矩 = |动力学峰值| + 关节摩擦（N·m）', fontsize=9)
    ax.set_title('25 关节扭矩预算（橙色/红色 = 余量 <1.5 / <1.2）', fontsize=11)
    ax.grid(axis='x', alpha=0.25, lw=0.5)
    _save(fig, path)


def fig_com(d, pr, path):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.4, 4.8))
    h = C.BASE_W / 2 * 1000
    a1.add_patch(Rectangle((-h, -h), 2 * h, 2 * h, fill=False, ec=INK, lw=1.2))
    a1.add_patch(Circle((0, 0), C.TT_D / 2 * 1000, fill=False, ec='#90a4ae', lw=0.9, ls='--'))
    com = d['com'] * 1000
    a1.plot(com[:, 0], com[:, 1], lw=0.7, color=ACC, alpha=0.55)
    a1.plot(com[:, 0], com[:, 1], '.', ms=1.2, color=ACC)
    for a in pr:
        a1.plot(a['com'][0] * 1000, a['com'][1] * 1000, 'o', ms=5, mfc='none', mec=BAD)
        a1.annotate(a['key'], (a['com'][0] * 1000, a['com'][1] * 1000), fontsize=6.8,
                    xytext=(3, 3), textcoords='offset points', color=BAD)
    a1.set_aspect('equal'); a1.grid(alpha=0.2, lw=0.5)
    a1.set_xlim(-155, 155); a1.set_ylim(-155, 155)
    a1.set_title('俯视：重心轨迹 / 支撑多边形 280×280', fontsize=10)
    a1.set_xlabel('x (mm)'); a1.set_ylabel('y (mm)')

    z = com[:, 2]
    a2.plot(d['t'], z, lw=1.2, color=ACC)
    a2.set_xlabel('t (s)'); a2.set_ylabel('重心高度 (mm)')
    a2.set_title('重心高度 / 骨盆浮动（蹲起）', fontsize=10)
    a2.grid(alpha=0.25, lw=0.5)
    a2b = a2.twinx()
    a2b.plot(d['t'], d['pel'][:, 2] * 1000, lw=1.0, ls='--', color=WARN)
    a2b.set_ylabel('骨盆 dz (mm)', color=WARN)
    a2b.tick_params(colors=WARN)
    _save(fig, path)


def fig_interf(d, stat, pm, path):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11.0, 4.6),
                                 gridspec_kw={'width_ratios': [1.15, 1]})
    wh = np.array([[w[1] for w in d['clr_hist']]]).ravel() if 'clr_hist' in d else None
    t = [w[0] for w in pm['hist']]
    g = [w[1] * 1000 for w in pm['hist']]
    a1.plot(t, g, lw=1.0, color=ACC)
    a1.axhline(0, color=BAD, lw=1.0)
    a1.axhline(-2, color=BAD, lw=0.7, ls=':')
    a1.axhline(6, color=WARN, lw=0.8, ls='--')
    a1.text(0.2, 6.4, '6 mm 判据', fontsize=7.5, color=WARN)
    a1.text(0.2, -3.6, '−2 mm（胶囊代理容差）', fontsize=7.5, color=BAD)
    a1.set_xlabel('t (s)'); a1.set_ylabel('全程最小间隙 (mm)')
    a1.set_title(f'干涉时间历程：{(g and min(g)) and round(min(g), 1)} mm ｜ '
                 f'穿透帧 {stat["npen"]}/{stat["ntot"]}', fontsize=9.5)
    a1.grid(alpha=0.25, lw=0.5)

    items = sorted(pm['pairs'].items(), key=lambda x: x[1][0])[:10]
    nm = [f'{a}\n↔ {b}' for (a, b), _ in items]
    v = [x[0] * 1000 for _, x in items]
    cols = [BAD if x < -2 else (WARN if x < 6 else '#2e7d52') for x in v]
    a2.barh(np.arange(len(v))[::-1], v, color=cols, height=0.66)
    a2.set_yticks(np.arange(len(v))[::-1]); a2.set_yticklabels(nm, fontsize=5.6)
    a2.axvline(0, color=INK, lw=0.8)
    a2.set_xlabel('最小间隙 (mm)')
    a2.set_title('最紧 10 对部件（全程最小值）', fontsize=9.5)
    a2.grid(axis='x', alpha=0.25, lw=0.5)
    fig.tight_layout()
    _save(fig, path)


def fig_envelope(out, path):
    fig, ax = plt.subplots(figsize=(6.6, 5.0))
    ax.add_patch(Rectangle((-170, -170), 340, 340, fill=False, ec=WARN, lw=1.2, ls='--'))
    ax.add_patch(Rectangle((-140, -140), 280, 280, fill=False, ec=INK, lw=1.4))
    ax.add_patch(Circle((0, 0), C.TT_D / 2 * 1000, fill=False, ec='#90a4ae', lw=0.9))
    ax.add_patch(Circle((0, 0), max(out['env_dance']['rad']) * 1000, fill=False, ec=ACC, lw=1.3))
    ax.text(0, max(out['env_dance']['rad']) * 1000 + 5,
            f"扫掠 Ø{max(out['env_dance']['rad']) * 2000:.0f}",
            ha='center', fontsize=8, color=ACC)
    ax.text(-137, -132, '底座 280×280', fontsize=8)
    ax.text(-168, 152, '包络判据 340×340', fontsize=8, color=WARN)
    ax.set_aspect('equal'); ax.grid(alpha=0.2, lw=0.5)
    ax.set_xlim(-200, 200); ax.set_ylim(-200, 200)
    ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)')
    ax.set_title('自转扫掠包络（±150° 全姿态）', fontsize=10.5)
    _save(fig, path)


def fig_fit(rows, path):
    h = np.array([r[0] for r in rows])
    ok = np.array([r[6] == 'PASS' for r in rows])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.2, 5.6), sharex=True,
                                 gridspec_kw={'height_ratios': [1.5, 1]})
    a1.plot(h, [r[1] for r in rows], lw=1.3, label='上臂段 ≥35')
    a1.plot(h, [r[2] for r in rows], lw=1.3, label='前臂段 ≥28')
    a1.plot(h, [r[3] for r in rows], lw=1.1, ls='--', label='大腿段 ≥38')
    a1.plot(h, [r[4] for r in rows], lw=1.1, ls='--', label='小腿段 ≥36')
    a1.axhline(35, color=MUT, lw=0.6, ls=':')
    a1.axhline(28, color=MUT, lw=0.6, ls=':')
    a1.set_ylabel('段长 (mm)'); a1.legend(fontsize=7.5, ncol=4, frameon=False)
    a1.grid(alpha=0.25, lw=0.5)
    a1.set_title('1/10 身高扫描：全身版新增的大腿/小腿段判据', fontsize=10)
    for x, o in zip(h, ok):
        a2.bar(x, 1, width=0.95, color='#2e7d52' if o else '#dfe5ea', ec='none')
    a2.set_yticks([]); a2.set_xlabel('身高 (mm)')
    a2.set_title(f'判定：可装 {h[ok].min():.0f}–{h[ok].max():.0f} mm（绿色）', fontsize=9.5)
    _save(fig, path)


def fig_squat(rows, path):
    hp = np.array(sorted({r[0] for r in rows}))
    kn = np.array(sorted({r[1] for r in rows}))
    dz = np.zeros((len(hp), len(kn)))
    rs = np.zeros_like(dz)
    for r in rows:
        i = int(np.where(hp == r[0])[0][0]); j = int(np.where(kn == r[1])[0][0])
        dz[i, j] = r[2]; rs[i, j] = r[4]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.6, 4.4))
    cs = a1.contourf(kn, hp, dz, levels=14, cmap='viridis')
    plt.colorbar(cs, ax=a1, label='骨盆下降 (mm)')
    a1.axhline(0, color='w', lw=0.8)
    for lv in (-45, -25):
        a1.contour(kn, hp, dz, levels=[lv], colors='w', linewidths=1.0, linestyles='--')
    a1.set_xlabel('膝屈 (°)'); a1.set_ylabel('髋屈 (°)')
    a1.set_title('蹲深 = 骨盆下降（白虚线 = 浮动行程 −25/−45）', fontsize=9.5)
    cs2 = a2.contourf(kn, hp, rs, levels=14, cmap='magma_r')
    plt.colorbar(cs2, ax=a2, label='闭链残差 (mm)')
    a2.set_xlabel('膝屈 (°)'); a2.set_ylabel('髋屈 (°)')
    a2.set_title('闭链残差（>6 mm 即脚垫吸不住）', fontsize=9.5)
    fig.tight_layout()
    _save(fig, path)


def fig_modules(path):
    fig, ax = plt.subplots(figsize=(10.2, 5.4))
    ax.set_xlim(-40, 420); ax.set_ylim(-20, 260)
    ax.axis('off')
    # 简化的正视图 + 模块标注
    ax.add_patch(Rectangle((60, 0), 150, 22, fc='#cfd8dc', ec='#546e7a'))
    ax.text(135, 11, 'M0 底座', ha='center', va='center', fontsize=8)
    ax.add_patch(Rectangle((105, 22), 60, 10, fc='#aebcc4', ec='#546e7a'))
    ax.text(135, 27, 'M1 转台', ha='center', va='center', fontsize=7)
    ax.plot([200, 200], [32, 232], color='#78909c', lw=6)
    ax.text(206, 120, 'M2 立柱龙门', fontsize=8, rotation=90, va='center')
    ax.add_patch(Rectangle((196, 132), 26, 16, fc='#e0e0e0', ec='#78909c'))
    ax.text(240, 140, 'M3 浮动腰托', fontsize=8)
    ax.add_patch(Circle((135, 106), 16, fc='#f5b942', ec='#8a4b00'))
    ax.text(135, 106, 'M4', ha='center', va='center', fontsize=8)
    # 腿
    for sx, lab in ((-1, '左腿链 M5'), (1, '右腿链 M5')):
        x0 = 135 + sx * 18
        ax.plot([x0, x0], [106, 57], color='#b7c5d0', lw=9, solid_capstyle='round')
        ax.plot([x0, x0], [57, 8], color='#b7c5d0', lw=7, solid_capstyle='round')
        ax.add_patch(Rectangle((x0 - 6, 50), 12, 14, fc='#2f3d45'))
        ax.add_patch(Rectangle((x0 + sx * 9 - 5, 96), 10, 22, fc='#2f3d45'))
        ax.add_patch(Rectangle((x0 - 14, 0), 28, 7, fc='#5d4037'))
    ax.text(70, 60, 'M5 腿链子装配\n(髋3+膝1+踝1)', fontsize=8, ha='right')
    ax.text(70, 20, 'M10 弹性脚垫', fontsize=8, ha='right')
    # 躯干与臂
    ax.plot([135, 135], [120, 164], color='#b7c5d0', lw=22, solid_capstyle='round')
    ax.add_patch(Circle((135, 184), 14, fc='#b7c5d0', ec='#5d7280'))
    ax.text(60, 184, 'M9 头模块', fontsize=8, ha='right')
    for sx in (-1, 1):
        x0 = 135 + sx * 26
        ax.plot([x0, x0 + sx * 8], [164, 126], color='#b7c5d0', lw=10, solid_capstyle='round')
        ax.plot([x0 + sx * 8, x0 + sx * 10], [126, 97], color='#b7c5d0', lw=9, solid_capstyle='round')
        ax.add_patch(Rectangle((x0 + sx * 4 - 5, 158), 10, 16, fc='#2f3d45'))
        ax.add_patch(Rectangle((x0 + sx * 8 - 5, 122), 10, 12, fc='#2f3d45'))
        ax.text(135 + sx * 60, 150, 'M7 肩三轴簇', fontsize=7.5, ha='center')
        ax.text(135 + sx * 62, 108, 'M8 臂链', fontsize=7.5, ha='center')
    ax.add_patch(Rectangle((222, 150), 18, 56, fc='#c9d4db', ec='#4e6472'))
    ax.text(246, 178, 'M6 躯干背包架', fontsize=8)
    ax.text(246, 56, 'M11 线缆服务环 ×9', fontsize=8)
    ax.add_patch(Rectangle((300, 90), 96, 120, fc='#fcfdfe', ec='#dfe5ea'))
    ax.text(304, 200, '快换层级', fontsize=8.5, color=ACC, fontweight='bold')
    for i, s in enumerate(['① 手办级：换 M12 内衬（3 min）',
                           '② 腿链级：FD-M5 燕尾（8 s/条）',
                           '③ 关节级：FD-M4 止口（12 s/件）',
                           '④ 主机级：FD-M1/M3（30–45 s）']):
        ax.text(304, 182 - i * 20, s, fontsize=7.2)
    ax.set_title('全身外骨骼模块划分与快换层级（正视示意）', fontsize=11)
    _save(fig, path)


def fig_cable(cab, path):
    fig, ax = plt.subplots(figsize=(10.2, 4.2))
    nm = [c['name'] for c in cab]
    v = [c['slack_mm'] for c in cab]
    cols = ['#2e7d52' if c['ok_bend'] else BAD for c in cab]
    ax.bar(range(len(v)), v, color=cols, width=0.7)
    ax.set_xticks(range(len(nm)))
    ax.set_xticklabels(nm, rotation=62, ha='right', fontsize=6.8)
    ax.set_ylabel('跨关节长度变化 (mm)')
    ax.set_title('线缆服务环需求：每个关节的 slack（服务环半径 10 mm，最小弯曲 9 mm）', fontsize=10)
    ax.grid(axis='y', alpha=0.25, lw=0.5)
    _save(fig, path)


def fig_compare(path, bom_full, bom_up, m_full):
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(10.8, 3.9))
    for ax, vals, ttl, unit in ((a1, [bom_up, bom_full], 'BOM（¥）', '¥'),
                                (a2, [3.11, m_full], '整机质量（kg）', 'kg'),
                                (a3, [3.5, 9.5], '装配工时（h）', 'h')):
        ax.bar(['上肢版\n12+1', '全身版\n24+1'], vals,
               color=['#90a4ae', ACC], width=0.55)
        for i, v in enumerate(vals):
            ax.text(i, v * 0.94, f'{v:.0f}' if unit == '¥' else f'{v:.2f}', ha='center',
                    va='top', color='white' if i else INK, fontsize=9)
        ax.set_title(ttl, fontsize=10)
        ax.grid(axis='y', alpha=0.2, lw=0.5)
        if unit == '¥':
            ax.axhline(1800, color=WARN, ls='--', lw=1.0)
            ax.text(1.42, 1840, 'B 档上限 1800', fontsize=7, color=WARN, ha='right')
    fig.suptitle('上肢版 vs 全身版：成本 / 质量 / 工时', fontsize=11.5)
    fig.tight_layout()
    _save(fig, path)


def fig_orbit(m_rot, r_off, path):
    fig, ax = plt.subplots(figsize=(6.4, 5.2))
    e = 50
    ax.add_patch(Rectangle((-140, -140), 280, 280, fill=False, ec=INK, lw=1.4))
    ax.add_patch(Circle((0, 0), C.TT_D / 2 * 1000, fill=False, ec='#90a4ae', lw=0.9))
    ax.add_patch(Circle((0, 0), (r_off * 1000 + 40), fill=False, ec=ACC, lw=1.2))
    ax.add_patch(Circle((0, 0), (r_off * 1000 + 40 + 2 * e), fill=False, ec=WARN, lw=1.2, ls='--'))
    ax.add_patch(Circle((e, 0), 8, fc=WARN, ec='none'))
    ax.annotate('', xy=(e, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='<->', color=WARN))
    ax.text(e / 2, 8, f'e={e}', fontsize=8, color=WARN, ha='center')
    ax.text(0, (r_off * 1000 + 40) + 6, 'v2 自转扫掠', fontsize=8, color=ACC, ha='center')
    ax.text(0, (r_off * 1000 + 40 + 2 * e) + 6, 'v3 自转+公转 扫掠', fontsize=8, color=WARN, ha='center')
    ax.set_aspect('equal'); ax.grid(alpha=0.2, lw=0.5)
    ax.set_xlim(-210, 210); ax.set_ylim(-210, 210)
    ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)')
    ax.set_title('公转预留：偏心 50 mm 时的扫掠包络', fontsize=10.5)
    _save(fig, path)


def fig_unload(rows, path):
    fig, ax = plt.subplots(figsize=(6.8, 4.0))
    eta = [r[0] for r in rows]
    ax.plot(eta, [r[1] for r in rows], 'o-', label='髋 pitch', lw=1.4)
    ax.plot(eta, [r[2] for r in rows], 's-', label='膝', lw=1.4)
    ax.plot(eta, [r[3] for r in rows], '^-', label='踝', lw=1.4)
    ax.axhline(0.15, color=BAD, ls='--', lw=1.1)
    ax.text(0.02, 0.153, 'SCS0009 堵转 0.15 N·m', color=BAD, fontsize=8)
    ax.set_xlabel('腰托卸载比 η（承担手办自重的比例）')
    ax.set_ylabel('深蹲姿态下需求扭矩 (N·m)')
    ax.set_title('卸载比是全身版的中心旋钮', fontsize=10.5)
    ax.legend(fontsize=8, frameon=False)
    ax.grid(alpha=0.25, lw=0.5)
    _save(fig, path)
