# 固件架构与接口边界

## 1. 分层

```
浏览器 (demo/index.html 或设备内置页)
        │  HTTP / JSON  (AP 或 STA)
        ▼
main.cpp          调度 + 安全（急停锁存、跟随断流、回零、状态 JSON）
        │  角度指令 (deg, deg/s)
        ▼
Axis (axis.cpp)   标定映射 / 软限位 / 梯形速度规划 / 热模型
        │  脉宽 µs
        ▼
LEDC 50Hz → 舵机
```

设计约束：

- **业务逻辑只跟“角度、速度”打交道**，不出现引脚号、脉宽常量。换主控只改 `config.h` 的引脚与
  LEDC 通道；换舵机只改 `JOINT_CFG` 的脉冲端点与速度上限。
- **参数三层分离**：出厂参数（`config.h`，编译期）/ 用户标定（NVS，运行期）/ 指令（HTTP，秒级）。
  用户标定永远被出厂硬限位夹住，改不坏机械。
- 序列器（`sequencer.cpp`）只产生角度，不碰硬件；因此 `demo/motion-core.js` 可以用同一套数学
  在浏览器里复现，两边算法改动必须同步（文件头已注明）。

## 2. 状态机

```
        ┌─────────┐  600ms   ┌────────┐  到位/12s 超时
 上电 → │  BOOT   │ ───────→ │ HOMING │ ────────→ 就绪
        └─────────┘          └────────┘
             │                    │
             │      ┌─────────────┼──────────────┐
             ▼      ▼             ▼              ▼
          ┌──────────────┐  ┌───────────┐  ┌──────────┐
          │  PRESET 运行 │  │  MANUAL   │  │  ESTOP   │
          │ (节拍序列)   │  │ (跟随/点动)│  │ (锁存)   │
          └──────────────┘  └───────────┘  └──────────┘
                 ↑ 选预设          ↑ 滑杆/点动      ↑ 急停按钮
                 └─────────────────┴────────────────┘
                        解除急停 → MANUAL（保持原位，不续跑）
```

要点：

- **ESTOP 是锁存态**：进入即冻结两轴位置并停序列器；只有 `POST /api/estop/clear` 能退出，
  退出后进入 MANUAL 并保持当前角度，避免“解除瞬间突然续跑”。
- **HOMING 不依赖传感器**：PWM 舵机无反馈，回零 = 以 25°/s 低速把两轴送到 0°（标定中点），
  12s 未到位判超时并报警（说明机构卡阻或负载过大）。
- **断流保护**：`stream=1` 的跟随指令若 1.5s 内没有新指令（例如手机滑杆松手后关页面），
  立即保持当前位置，不许继续运动。

## 3. 安全链（四层，逐层独立生效）

| 层 | 位置 | 手段 | 触发后果 |
| --- | --- | --- | --- |
| L1 结构 | 机构/装配 | 机械硬限位、舵机行程内不碰壳 | 物理阻挡 |
| L2 固件夹取 | `Axis::setTarget` | 软限位 ⊂ 机械硬限位；脉宽夹在 500–2500µs | 指令被静默夹住 |
| L3 运动约束 | `Axis::update` | 速度 ≤ 关节上限且 ≤120°/s；加速度 ≤600°/s²；梯形规划 | 指令再大也只能按上限走 |
| L4 热与电 | `Axis::update` + 硬件 | 热模型：满速 70s 推到 1.0；>0.70 降速 75%，>1.60 只允许保持；硬件 2A 保险丝 + 3A 降压限流 | 降速 / 停机 / 熔断 |

角度域固定为 **-90°..+90°**，`pulseMinUs/pulseMaxUs` 只负责把角度映射到脉宽；这样上位机、
网页、固件三方的角度语义永远一致，标定不会改变“0° 就是摆正”这件事。

## 4. 参数模型

`JointCfg`（`include/config.h`，编译期）

| 字段 | 含义 | pan 出厂值 | pitch 出厂值 |
| --- | --- | --- | --- |
| `hardMin/hardMax` | 机械硬限位，永不可越 | -85 / 85 | -18 / 45 |
| `softMin/softMax` | 出厂软限位，可被用户收窄 | -60 / 60 | -12 / 32 |
| `pulseMinUs/pulseMaxUs` | -90°/+90° 对应脉宽 | 500 / 2500 | 500 / 2500 |
| `maxSpeedDegS` | 单关节速度上限 | 100 | 70 |
| `accelDegS2` | 单关节加速度上限 | 400 | 300 |
| `invert` | 装配方向相反时取负 | false | false |

`AxisCal`（NVS，运行期）：`pulseMinUs / pulseMaxUs / softMin / softMax`，写入前做三重校验，
任何一项越界都拒绝（HTTP 422），保证“用户永远改不出危险参数”。

## 5. HTTP 接口

基地址：`http://192.168.4.1`（AP）或 `http://<sta-ip>` / `http://figuredrive.local`。
全部响应带 `Access-Control-Allow-Origin: *`，因此本地 `demo/index.html` 可以直接连真机。

| 方法 | 路径 | 参数（form-urlencoded） | 说明 |
| --- | --- | --- | --- |
| GET | `/` | — | 内置控制页（约 11KB，flash 内） |
| GET | `/api/state` | — | 完整状态 JSON（见下） |
| POST | `/api/pose` | `pan,pitch[,speed][,stream=1]` | 绝对角度；`stream=1` 开启 1.5s 断流保护 |
| POST | `/api/jog` | `axis=pan\|pitch\|0\|1, delta` | 相对点动，速度固定 30°/s |
| POST | `/api/preset` | `name=idle\|center\|sway\|dance\|greet` | 切换预设，退出手动模式 |
| POST | `/api/bpm` | `v=40..160` | 设定 BPM（越界自动夹取）并写 NVS |
| POST | `/api/estop` | — | 锁存急停 |
| POST | `/api/estop/clear` | — | 解除急停，进入手动保持 |
| POST | `/api/home` | — | 重新回零 |
| POST | `/api/calib` | `axis, pmin, pmax, smin, smax` | 写标定，越界返回 422 |
| POST | `/api/calib/reset` | `axis` | 恢复出厂标定 |

错误码：`400` 参数缺失/非法、`422` 标定被安全限位拒绝、`423` 急停锁存中、`429` 指令过快
（<20ms 一条）。

`/api/state` 结构：

```json
{
  "ok": true, "fw": "0.5.0", "uptime": 12.3,
  "estop": false, "homed": true, "manual": false,
  "preset": "sway", "bpm": 90.0, "beatPhase": 0.42,
  "net": {"mode": "ap", "ip": "192.168.4.1", "rssi": 0},
  "joints": [
    {"name":"pan","pos":-12.3,"target":-12.0,"vel":18.2,
     "softMin":-60,"softMax":60,"hardMin":-85,"hardMax":85,
     "pulseMinUs":500,"pulseMaxUs":2500,"pulseUs":1245,
     "maxSpeed":100,"heat":0.12},
    { "...": "pitch 同结构" }
  ]
}
```

## 6. 节拍模型

- `beat = 60 / BPM`，BPM 限制 40–160（4/4 拍，默认 90 → 每拍 667ms）。
- 预设：`idle` 呼吸（0.15Hz 正弦）、`center` 静止、`sway` 4 拍 8 字、`dance` 8 拍关键帧表 +
  拍内弹跳、`greet` 6 拍一次性（结束自动回 `center`）。
- 关键帧表在 `sequencer.cpp` 顶部，改动作观感只改表，不动调度逻辑。

## 7. 与其它角色的接口边界

**对结构**：盒体 150×110×55，立柱高 45（1/12 版可换 45/30），托架宽 76；关节原点 =
台面中心（pan 轴）+ 托架上表面（pitch 轴）；线序见 `docs/wiring.svg`。

**对控制/算法**：只暴露 HTTP JSON。若要接入外部算法（例如音频驱动跳舞），用
`/api/pose` 以 20Hz 以上流式下发即可，固件会做限幅+限速；不需要改固件。
未来升级 WebSocket/串口二进制协议时，`Axis` 与 `Sequencer` 接口不变。

**对多手办配置化**（后续路线）：把 `JOINT_CFG` 从编译期数组改为 `profiles/*.json`（关节数、
限位、脉冲、速度、预设表），启动时按 NVS 里选中的 profile 加载，`Axis` 只依赖结构体，
不需要改动。当前 G1-05 固定 2 轴，先把单机跑通再抽配置层。

## 8. 已知限制

- 无位置反馈：靠回零建立参考，负载下被人为掰动后需要重新回零。
- 无电流采样：堵转靠“热模型 + 保险丝”，不是真正的过流保护；如需精确保护，加 INA219（¥6）。
- 单页 WebServer 为同步实现，最多同时服务 1–2 个客户端；够用，但不要拿来做多端并发演示。
- 舵机 PWM 抖动取决于 core 的 LEDC 实现，实测 50Hz ±0.4%，肉眼不可见。
