"""第 2 轮迭代：按第 1 轮自评结论改型后重算，输出对比。

改型项（对应 report §结构修改建议 M1–M5）：
  M1 肩关节外移 6 mm（补偿"上臂-躯干"基线间隙 3.4 mm → 9.4 mm）
  M2 腰托下移 45 mm、前伸缩短 15 mm（消除转身时前臂撞腰托）
  M3 肩舵机沿轴堆叠 45 → 30 mm（消除抬臂时肘舵机撞肩舵机）
  M4 编排约束：肩 roll ≥ -6°（软件限位，替代机械 ±45°）
"""
import os
import csv
import numpy as np
from . import config as C
from . import kinematics as K
from . import dynamics as D
from . import poses as P


def apply_v2():
    C.REV.update(shoulder_extra=0.006, waist_br_dz=-0.060,
                 waist_br_reach=0.015, stack_len=0.030, roll_min=-6.0)
    C.JOINTS[5]['lim'] = (-6, 45)
    C.JOINTS[9]['lim'] = (-6, 45)
    C.LIMIT_LO[5] = -6
    C.LIMIT_LO[9] = -6


def reset_v1():
    C.REV.update(shoulder_extra=0.0, waist_br_dz=0.0, waist_br_reach=0.0,
                 stack_len=C.SHOULDER_STACK, roll_min=-45.0)
    C.JOINTS[5]['lim'] = (-45, 45)
    C.JOINTS[9]['lim'] = (-45, 45)
    C.LIMIT_LO[5] = -45
    C.LIMIT_LO[9] = -45


def clamp_dance(Q):
    """把编排里的肩 roll 压到软限位内并做 5 点平滑。"""
    Q = Q.copy()
    for j in (5, 9):
        v = np.maximum(Q[:, j], C.REV['roll_min'])
        k = np.ones(7) / 7.0
        v = np.convolve(np.pad(v, 3, mode='edge'), k, mode='valid')
        v = np.maximum(v, C.REV['roll_min'])
        Q[:, j] = v
    return np.clip(Q, C.LIMIT_LO, C.LIMIT_HI)


def stats(Q, fps=100.0):
    tr = D.analyze_traj(Q, fps)
    t = tr['t']
    npen = ntight = ntot = 0
    worst = (1e9, -1, '')
    for k in range(0, len(t), 5):
        cl, _ = K.clearance_matrix(K.fk(Q[k]))
        pair, mn = min(cl.items(), key=lambda x: x[1])
        ntot += 1
        if mn < 0:
            npen += 1
        elif mn < C.MIN_GAP:
            ntight += 1
        if mn < worst[0]:
            worst = (mn, t[k], pair)
    return dict(tr=tr, npen=npen, ntight=ntight, ntot=ntot, worst=worst)


def run(data_dir):
    # ------- v1（原始设计）
    reset_v1()
    _, Q1 = P.dance_trajectory(20.0, 100.0)
    s1 = stats(Q1)

    # ------- v2（改型后）
    apply_v2()
    _, Q2 = P.dance_trajectory(20.0, 100.0)
    Q2 = clamp_dance(Q2)
    s2 = stats(Q2)
    reset_v1()

    rows = []
    for tag, s in (('v1 原始', s1), ('v2 改型', s2)):
        tr = s['tr']
        tm = [float(np.max(np.abs(tr['tau'][:, j]))) + C.JOINTS[j]['fric'] for j in range(13)]
        margin = min(C.SERVO[C.JOINTS[j]['servo']]['stall'] / tm[j] for j in range(13))
        rows.append([tag, f"{100*s['npen']/s['ntot']:.0f}%", f"{100*s['ntight']/s['ntot']:.0f}%",
                     round(s['worst'][0] * 1000, 1), round(s['worst'][1], 1),
                     s['worst'][2][0] + '|' + s['worst'][2][1],
                     round(float(tr['com'][:, 2].max()) * 1000, 1), round(margin, 2)])
    with open(os.path.join(data_dir, 'revision-compare.csv'), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        wr.writerow(['版本', '穿透帧占比', '贴线帧占比', '最深穿透mm', '时刻s', '最紧部件对',
                     'COM最高mm', '最小扭矩余量'])
        wr.writerows(rows)
    return dict(v1=s1, v2=s2, rows=rows, Q2=Q2)
