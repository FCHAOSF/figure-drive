# FigureDrive 05 · 两轴动作与音乐同步（打样前动态样品）

**一句话**：两轴（水平旋转 + 俯仰）只能让整只人偶动，不能让它的关节动。所以 05 的动作语汇不是"摆姿势"，而是**用节拍在空间里画轨迹**——15 条预设 + 一套节拍映射规则 + 一个可离线播放的演示，用来在打样前评审"这套机构动起来够不够好看"。

| 交付物 | 路径 | 用途 |
|---|---|---|
| 可视化演示 | [demo/index.html](demo/index.html) | 双击即可播放，无依赖、无服务器、无 CDN |
| 动作 JSON（固件） | [build/motions_compiled.json](build/motions_compiled.json) | 35 条轨迹（15 预设 × 3 手办），1/32 拍定长表 |
| 动作源（作者态） | [presets/](presets/) | 15 个 JSON，用"拍"和曲线表达意图 |
| 节拍图 | [build/beatmap.json](build/beatmap.json) | BPM / 拍点 / 首拍 / 每拍强度 / 小节能量 |
| 编排 | [choreography/showcase_28bars.json](choreography/showcase_28bars.json) | 28 小节 = 60s 的展示序列 |
| 能力边界 | [05_capability_boundaries.md](05_capability_boundaries.md) | 两轴能做什么、不能做什么、参数怎么来的 |
| 演示音轨 | [audio/track_showcase.wav](audio/track_showcase.wav) | 112 BPM / 4/4 / 28 小节，自制，含节奏真值 |

---

## 1. 怎么看

```bash
# 方式 A：直接双击（推荐，演示已内联全部数据与音频）
open demo/index.html            # Windows 直接双击 index.html

# 方式 B：起服务（改代码后热刷新更方便）
cd demo && python3 -m http.server 8815   # 浏览器打开 http://127.0.0.1:8815/

# 方式 C：直接把某一段发给别人看（深链）
demo/index.html?beat=68&profile=fig_1_10&autoplay=1
```

深链参数：`beat=<拍>` 起播位置、`profile=fig_1_12|fig_1_10|fig_generic` 手办配置、`preset=<预设 id>` 单条试演、`autoplay=1` 自动播。

界面上：空格播放/暂停、←/→ 跳一拍、点时间轴跳小节、点右侧动作库单条循环试演、拖拽画布绕看、滚轮缩放、勾选"俯仰包络"显示 ±15/20° 的扇面。

---

## 2. 数据流（演示与固件同源）

```
config/axes.json ─┐
config/figure_profiles.json ─┤
presets/*.json（作者态：sine / pulse / keyframes，单位=拍）
        │
        │  tools/compile_motions.py
        │   · 套手办增益（1/10 压俯仰）
        │   · 越限则整段等比降幅（保形，不削波）
        │   · 校验 |角速度| |角加速度| 并反推最小攻击时间
        ▼
build/motions_compiled.json   1/32 拍定长表 + 指标 + 力矩校核
        │                              │
        │ tools/build_demo_data.py     │ 固件直接读（约 1KB/条）
        ▼                              ▼
demo/js/data_bundle.js          50Hz 线性插值 + 0.5 拍交叉淡入
        │
        │ demo/js/interp.js  ← 与 Python 参考实现逐点交叉校验（见 §6）
        ▼
        画面里的 yaw / pitch 就是固件将来会跑出来的角度
```

关键设计：**作者态用"拍"，运行时才用"秒"**。换 BPM 只改回放速度，不改动作形状；换手办只换增益与限位，不改时间轴。尺寸差异全部收敛在 `config/figure_profiles.json` 里。

---

## 3. 动作库（15 条）

`yaw / pitch` 列的数值是 1/12 手办编译后的实际行程（已含限位收缩）。

| # | id | 名称 | 类别 | 小节 | yaw | pitch | 支持 | 要点 |
|---|---|---|---|---|---|---|---|---|
| 1 | `p01_idle_breath` | 呼吸待机 | idle | 2 | -2…2° | -1…2° | 1/12 · 1/10 | 展台底噪动作，齿轮间隙的听诊器 |
| 2 | `p02_sway_1bar` | 单小节侧摆 | groove | 1 | -12…12° | -2…2° | 1/12 · 1/10 | 最小可用律动单元，yaw 主导、pitch 反相 1 拍 |
| 3 | `p03_sway_2bar` | 两小节宽摆 | groove | 2 | -20…20° | -1…2° | 1/12 · 1/10 | 乐句级游走 + 每拍小落点，主歌用 |
| 4 | `p04_nod_beat` | 逐拍点头 | groove | 1 | -5…5° | 0…7° | 1/12 · 1/10 | 俯仰轴验收动作，1-0.5-0.8-0.5 节奏型 |
| 5 | `p05_bounce_2bar` | 弹跳律动 | groove | 2 | -8…8° | -5…9° | 1/12 · 1/10 | 正反拍交替上下弹，负向抬起是「弹」的来源 |
| 6 | `p06_figure8` | 横 8 字 | groove | 2 | -16…16° | -6…6° | 1/12 · 1/10 | 两轴 1:2 频率 + 90° 相位，末端画 8 字 |
| 7 | `p07_twist_step` | 扭腰踏步 | groove | 2 | -22…18° | 0…2° | 1/12 · 1/10 | 关键帧步进，机器人感，故意留停顿 |
| 8 | `p08_rise_fall` | 起落波浪 | groove | 4 | -10…10° | -8…6° | 1/12 · 1/10 | 16 拍一轮慢起慢落（0.28Hz），进编排会拉低密度 |
| 9 | `p09_pose_present` | 侧身亮相 | pose | 2 | -28…0° | 0…6° | 1/12 · 1/10 | 1 拍转 3/4 侧、停 6 拍，含 0.6° 微呼吸防死机感 |
| 10 | `p10_bow` | 鞠躬谢幕 | pose | 2 | 0° | 0…20° | 1/12 · 1/10 | 作者写 24°，1/12 被限位收到 20°，1/10 收到 11.6° |
| 11 | `p11_look_up` | 仰望 | pose | 2 | -6…6° | -12…0° | 1/12 · 1/10 | 唯一持续后仰的动作，看脚是否离板 |
| 12 | `p12_shimmy` | 快速碎摆 | groove | 1 | -14…14° | -3…3° | 1/12 · 1/10 | 2 拍一个来回（1.9Hz），速度裕度最紧 |
| 13 | `p13_peak_hit` | 副歌重击 | accent | 2 | -22…22° | -1…11° | 1/12 · 1/10 | 只在首拍重压，其余拍几乎不动，最省行程最有冲击 |
| 14 | `p14_windmill` | 大回环 | groove | 4 | -35…35° | -10…8° | 1/12 only | 16 拍一个整圆；1/10 会被限位压成扁椭圆故不登记 |
| 15 | `p15_settle` | 收势回正 | transition | 2 | -11…24° | -4…8° | 1/12 · 1/10 | 欠阻尼收敛 24→-11→5→-2.5→0，一次性不循环 |

编排（28 小节 = 60s）：`前奏 p01 p02` → `主歌 p03 p04 p05 p06` → `推进 p07 p12` → `副歌 p13 p14` → `收势 p10 p09 p15`。`p08`/`p11` 只做手动试演（太慢，进选段会掉节奏密度）。

---

## 4. 节拍怎么变成动作

规则在 `config/music_sync_rules.json`，核心是**两轴分工**：

| | yaw（水平旋转） | pitch（俯仰） |
|---|---|---|
| 音乐角色 | 乐句轴：旋律/和声的左右游走 | 脉冲轴：鼓点冲击与重心起伏 |
| 周期单位 | 小节（1/2/4/8） | 拍（0.5/1/2/4） |
| onset 响应 | 15%（多了会放大 0.8° 级齿轮间隙抖动） | 100%（唯一能表达"打击"的轴） |
| 叠加规则 | 每小节 +0.8° 呼吸偏移 | 首拍 +3° 下压、二四拍 -1.2° 反打 |

其它约定：

- **脉冲包络**是 `(1-e^-(f/a)²)·e^-(f/d)²` 并在 f=0 处值与斜率都为 0 —— 拍点上不会产生速度/加速度台阶，否则 50Hz 表插值会在每个拍点抖一下。
- **安全策略是整段等比降幅（保形），不是逐点裁剪**：裁剪会改变轨迹形状并制造加速度尖峰，降幅只损失幅度、保留节奏。
- **手办适配**：yaw 只乘 0.9（转动惯量 ∝ r²，且 r 很小），pitch 乘 0.78（重心高 35%、质量 ×2），时间和节奏不随尺寸变化。
- **节拍时钟**以 `beatmap.beats[0]` 为 t=0，按 BPM 推算拍号，不累积漂移；切换预设用 0.5 拍 smootherstep 交叉淡入，避免位置突跳。

节拍检测（`tools/beat_detect.py`，纯离线、可解释）：
谱通量 → 自相关+谐波梳+速度先验定 BPM → DP 拍点跟踪（Ellis 2007）→ 拍号投影+最小二乘拟合等距栅格 → 用"和声变化（40-200Hz 基频突变）+ 低频能量"两条线索投票定首拍。
首拍投票分不清时（4/4 全底鼓的曲子两条线索会打平）支持 `--phase` 人工指定，不硬猜。

---

## 5. 固件接口约定

```jsonc
// build/motions_compiled.json（节选）
{
  "rate_per_beat": 32,
  "axes": ["yaw", "pitch"],          // 表内顺序固定
  "motions": [{
    "key": "p04_nod_beat@fig_1_12",
    "beats": 4, "bars": 1, "loop": true,
    "tables": { "yaw": [...129 个数...], "pitch": [...] },
    "fit_gain": { "yaw": 1.0, "pitch": 1.0 },
    "angles": { "pitch": { "min": 0, "max": 7.0, "limit": [-15, 20] } },
    "metrics": { "axes": { "pitch": { "max_vel_deg_s": 94.2, "vel_limit": 220,
                                      "max_acc_deg_s2": 2736, "acc_limit": 2800,
                                      "pulse_attack_beats": 0.24,
                                      "suggested_attack_beats": 0.236 } } }
  }]
}
```

- 表长 = `beats*32 + 1`，**末点 = 首点**，直接循环；位置 = `局部拍 × 32`，相邻两点线性插值。
- 50Hz 主循环里跑：`t_beat = (now - t0) × bpm / 60`，不额外积分，天然不漂。
- 交叉淡入：`0.5 拍` 内对两表求和加权（smootherstep）。
- `fit_gain < 1` 说明该预设在该手办上触到限位/限速，已整段等比缩到该系数——固件不需要再做限幅。
- 状态回传建议（05 打样阶段最小集）：`{ready, playing, preset_id, beat, yaw_deg, pitch_deg, err_flags}`，`err_flags` 至少含 `限位命中 / 跟随误差超阈 / 音频失锁`。

---

## 6. 验证结果（都可复现）

| 项目 | 结果 | 命令 |
|---|---|---|
| 节拍检测 vs 自建音轨真值 | BPM 112.0 → 检测 112.0（误差 0）；拍点误差中位数 **0.1 ms**、最大 0.2 ms；首拍相位正确（shift 0） | `python3 tools/beat_detect.py` |
| 拍点栅格拟合残差 | 标准差 2.28 ms / 最大 7.65 ms（说明 DP 漏拍已被拍号投影补回） | 同上 |
| 动作限位/限速/限加速度 | 35 条轨迹**全部在限内**，无超限项；仅 p10 因作者写 24° 被限位收到 20° | `python3 tools/compile_motions.py` |
| 演示 ↔ 固件一致性 | JS 与 Python 对 35 条 × 33 点采样，最大偏差 **5.0e-10°** | `python3 tools/crosscheck_interp.py && node tools/crosscheck_interp.mjs` |
| 力矩校核 | pitch 需 0.41 kg·cm（1/12@20°）/ 0.71（1/10@15°），MG996R 额定 8.5 → 12–20× 余量 | 编译报告 `metrics.torque` |

重新生成全部产物：

```bash
python3 tools/synth_track.py        # 合成音轨 + 真值
python3 tools/beat_detect.py        # 节拍图（失败会 exit 3）
python3 tools/compile_motions.py    # 编译 + 校验
python3 tools/build_demo_data.py    # 打 bundle
python3 tools/crosscheck_interp.py && node tools/crosscheck_interp.mjs
```

依赖：Python 3.10+ 与 `numpy`（检测/编译/合成需要），演示本身零依赖。演示里放的音轨是程序合成的 112 BPM 参考曲（授权干净、带真值），换成真实曲目只需 `python3 tools/beat_detect.py <你的音频>` 重新出 beatmap。

---

## 7. 已知限制（不遮掩）

- 动作库只覆盖"整只人偶的空间轨迹"，**不含任何肢体姿态动画**；页面里手办的姿势是静态的，`config/figure_poses.json` 只是给演示摆的静姿。
- 手工拍的拍点会有 ±10~30ms 抖动，本方案用等距栅格覆盖，因此**不做渐慢/渐快（rubato）**。真实曲目若有明显速度变化，需要分段落多次检测。
- 节拍检测在"首拍无强低频"的曲目上会退化为人工指定相位；`confidence.downbeat_phase < 0.3` 时应改用 `--phase`。
- 演示的"被动惯性"（手办上身随加速度轻摆）是**机构的机械柔性示意**，不是 05 能驱动的自由度——这在评审时要说清楚，否则会被当成"能动手臂"。
- 单条动作 1 小节到 4 小节，没有长序列记忆；跨小节的变化靠编排切换，不靠动作内部的相位累积。
