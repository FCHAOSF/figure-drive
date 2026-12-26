"""SIM-M · 舞蹈动画（MP4 + GIF）"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from . import config as C
from . import kinematics as K
from . import poses as P
from . import render as R


def _frame(fig, ax3, ax2, Q, tau, com, k, t, trail):
    ax3.clear()
    ax2.clear()
    sc = K.fk(Q[k])
    from .kinematics import capsules as caps_fn
    sc['caps'] = caps_fn(sc)
    sc['com'] = com[k]
    cam = R.Cam(yaw=-40, pitch=15, scale=790, center=(0, 0, 0.218))
    s = R.Scene(ax3, cam)
    R.draw_machine(s, sc)
    s.flush()
    R.style_axes(ax3, (-215, 215), (-200, 218))

    # 事件标签
    lab = P.dance_events()[0][1]
    for tt, nm in P.dance_events():
        if t >= tt:
            lab = nm
    ax3.text(0.02, 0.97, f't = {t:5.2f} s', transform=ax3.transAxes,
             fontsize=9, va='top', color='#37474f', family='monospace')
    ax3.text(0.02, 0.91, lab, transform=ax3.transAxes, fontsize=10, va='top',
             color='#0b5c8a', fontweight='bold')
    # 最大扭矩指示
    jm = int(np.argmax(np.abs(tau[k]) + np.array([j['fric'] for j in C.JOINTS])))
    ax3.text(0.02, 0.845, f'最大需求扭矩 {C.JOINT_NAMES[jm]}'
             f' {(abs(tau[k, jm]) + C.JOINTS[jm]["fric"]):.3f} N·m',
             transform=ax3.transAxes, fontsize=7.5, va='top', color='#546e7a')

    # 俯视
    h = C.SUPPORT_HALF * 1000
    ax2.add_patch(Rectangle((-h, -h), 2 * h, 2 * h, fill=False, ec='#37474f', lw=1.2))
    ax2.add_patch(Circle((0, 0), C.TURNTABLE_D / 2 * 1000, fill=False, ec='#90a4ae', lw=0.8, ls='--'))
    tr = np.array(trail)
    if len(tr) > 2:
        ax2.plot(tr[:, 0], tr[:, 1], lw=0.9, color='#0b5c8a', alpha=0.55)
    ax2.plot([com[k, 0] * 1000], [com[k, 1] * 1000], 'o', ms=5, color='#c62828')
    ax2.plot([0], [0], '+', ms=7, color='#c62828', alpha=0.5)
    ax2.set_xlim(-165, 165)
    ax2.set_ylim(-165, 165)
    ax2.set_aspect('equal')
    ax2.grid(True, lw=0.4, color='#eceff1')
    ax2.tick_params(labelsize=6.5)
    ax2.set_xlabel('x (mm)', fontsize=7)
    ax2.set_ylabel('y (mm)', fontsize=7)
    ax2.set_title('俯视：重心投影 / 支撑多边形', fontsize=8)


def make(d, outdir, fps=25):
    t_all, Q, tau, com = d['t'], d['Q'], d['tau'], d['com']
    step = int(round(1.0 / (t_all[1] - t_all[0]) / fps))
    idx = list(range(0, len(t_all), step))
    fig = plt.figure(figsize=(9.6, 4.9), dpi=100)
    ax3 = fig.add_axes([0.0, 0.0, 0.63, 1.0])
    ax2 = fig.add_axes([0.63, 0.10, 0.35, 0.80])
    trail = []

    def draw(k):
        trail.append((com[k, 0] * 1000, com[k, 1] * 1000))
        _frame(fig, ax3, ax2, Q, tau, com, k, t_all[k], trail)

    # MP4
    mp4 = os.path.join(outdir, 'dance.mp4')
    from matplotlib.animation import FFMpegWriter
    wr = FFMpegWriter(fps=fps, bitrate=2200)
    with wr.saving(fig, mp4, dpi=100):
        for k in idx:
            draw(k)
            wr.grab_frame()
    print('  ->', os.path.basename(mp4))

    # GIF（半帧率、缩一档）
    gif = os.path.join(outdir, 'dance.gif')
    from PIL import Image
    frames = []
    for k in idx[::2]:
        draw(k)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        frames.append(Image.fromarray(buf).resize((720, 368), Image.LANCZOS)
                      .convert('P', palette=Image.ADAPTIVE, colors=96))
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=80,
                   loop=0, optimize=True)
    print('  ->', os.path.basename(gif))
    plt.close(fig)
