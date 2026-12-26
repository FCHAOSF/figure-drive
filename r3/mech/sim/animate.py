"""SIM-M r3 · 26 s 全身舞蹈动画（MP4 + GIF）"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from . import config as C
from . import kinematics as K
from . import poses as P
from . import render as R

GROUPS = [('头', [3, 4]), ('腰', [1, 2]), ('左臂', list(range(5, 10))),
          ('右臂', list(range(10, 15))), ('左腿', list(range(15, 20))),
          ('右腿', list(range(20, 25))), ('自转', [0])]


def _frame(fig, ax3, ax2, axb, d, k, trail):
    Q, t, tau, com, resid = d['Q'], d['t'], d['tau'], d['com'], d['resid']
    pel = d['pel'][k]
    ax3.clear(); ax2.clear(); axb.clear()
    sc = K.fk(Q[k], C.H_NOM, pel=pel)
    sc['caps'] = K.capsules(sc)
    sc['com'] = com[k]
    cam = R.Cam(yaw=-38, pitch=14, scale=1100, center=(0, 0, 0.200))
    s = R.Scene(ax3, cam)
    R.draw_machine(s, sc)
    s.flush()
    R.style_axes(ax3, (-188, 188), (-210, 246))

    lab = P.dance_events()[0][1]
    for tt, nm in P.dance_events():
        if t[k] >= tt:
            lab = nm
    ax3.text(0.015, 0.965, f't = {t[k]:5.2f} s', transform=ax3.transAxes, fontsize=9.5,
             va='top', color='#37474f', family='monospace')
    ax3.text(0.015, 0.905, lab, transform=ax3.transAxes, fontsize=10.5, va='top',
             color='#0b5c8a', fontweight='bold')
    jm = int(np.argmax(np.abs(tau[k]) + C.FRIC))
    ax3.text(0.015, 0.845, f'最大需求扭矩 {C.JNAMES[jm]} '
             f'{abs(tau[k, jm]) + C.FRIC[jm]:.3f} N·m',
             transform=ax3.transAxes, fontsize=7.6, va='top', color='#546e7a')
    ax3.text(0.015, 0.795, f'闭链残差 {resid[k] * 1000:.1f} mm ｜ 骨盆 z {pel[2] * 1000:+.0f} mm'
             f' ｜ 自转 {Q[k, 0]:+.0f}°', transform=ax3.transAxes, fontsize=7.6,
             va='top', color='#546e7a')

    # 俯视
    h = C.BASE_W / 2 * 1000
    ax2.add_patch(Rectangle((-h, -h), 2 * h, 2 * h, fill=False, ec='#37474f', lw=1.1))
    ax2.add_patch(Circle((0, 0), C.TT_D / 2 * 1000, fill=False, ec='#90a4ae', lw=0.8, ls='--'))
    tr = np.array(trail)
    if len(tr) > 2:
        ax2.plot(tr[:, 0], tr[:, 1], lw=0.9, color='#0b5c8a', alpha=0.5)
    ax2.plot([com[k, 0] * 1000], [com[k, 1] * 1000], 'o', ms=5, color='#c62828')
    ax2.plot([0], [0], '+', ms=7, color='#c62828', alpha=0.45)
    ax2.set_xlim(-158, 158); ax2.set_ylim(-158, 158)
    ax2.set_aspect('equal'); ax2.grid(True, lw=0.35, color='#eceff1')
    ax2.tick_params(labelsize=6.5)
    ax2.set_xlabel('x (mm)', fontsize=7); ax2.set_ylabel('y (mm)', fontsize=7)
    ax2.set_title('俯视：重心 / 支撑 / 自转', fontsize=8)

    # 各组活动度（证明每个部位都在动）
    axb.set_xlim(0, 1.0); axb.set_ylim(-0.75, len(GROUPS) - 0.25)
    axb.axis('off')
    axb.set_title('各组活动度', fontsize=8, pad=3)
    for i, (nm, idx) in enumerate(GROUPS):
        y = len(GROUPS) - 1 - i
        act = 0.0
        for j in idx:
            rng = max(C.LIM_HI[j] - C.LIM_LO[j], 1e-6)
            act = max(act, abs(Q[k, j] - 0.5 * (C.LIM_HI[j] + C.LIM_LO[j])) / (rng / 2))
        axb.add_patch(Rectangle((0, y - 0.32), 1.0, 0.62, fc='#eceff1', ec='none'))
        axb.add_patch(Rectangle((0, y - 0.32), min(act, 1.0), 0.62,
                                fc='#0b5c8a' if act > 0.25 else '#90a4ae', ec='none'))
        axb.text(-0.08, y, nm, ha='right', va='center', fontsize=7.0, color='#37474f')


def make(d, outdir, fps=25):
    t_all = d['t']
    step = max(1, int(round(1.0 / (t_all[1] - t_all[0]) / fps)))
    idx = list(range(0, len(t_all), step))
    fig = plt.figure(figsize=(11.2, 5.2), dpi=100)
    ax3 = fig.add_axes([0.005, 0.01, 0.545, 0.98])
    ax2 = fig.add_axes([0.575, 0.13, 0.215, 0.74])
    axb = fig.add_axes([0.845, 0.13, 0.145, 0.74])
    trail = []

    def draw(k):
        trail.append((d['com'][k, 0] * 1000, d['com'][k, 1] * 1000))
        _frame(fig, ax3, ax2, axb, d, k, trail)

    from matplotlib.animation import FFMpegWriter
    mp4 = os.path.join(outdir, 'fullbody-dance.mp4')
    wr = FFMpegWriter(fps=fps, bitrate=2600)
    with wr.saving(fig, mp4, dpi=100):
        for k in idx:
            draw(k)
            wr.grab_frame()
    print('  ->', os.path.basename(mp4))

    from PIL import Image
    gif = os.path.join(outdir, 'fullbody-dance.gif')
    frames = []
    for k in idx[::2]:
        draw(k)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        frames.append(Image.fromarray(buf).resize((840, 390), Image.LANCZOS)
                      .convert('P', palette=Image.ADAPTIVE, colors=96))
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=80, loop=0, optimize=True)
    print('  ->', os.path.basename(gif))
    plt.close(fig)
