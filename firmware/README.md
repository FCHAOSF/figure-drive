# FigureDrive G1-05 固件

ESP32-C3 SuperMini + 2×PWM 舵机（水平 MG90S / 俯仰 MG996R），Wi-Fi 网页控制，2 轴回零与节拍动作。

## 快速开始

```bash
pio run                 # 编译（首次联网下载工具链）
pio run -t upload       # 烧录
pio device monitor -b 115200
```

上电后连 Wi-Fi `FigureDrive-05` / `figure005`，打开 `http://192.168.4.1`。

烧录细节、标定流程、测试用例与验收清单见 [../docs/flashing-and-test.md](../docs/flashing-and-test.md)，
架构与 HTTP 接口见 [../docs/firmware-architecture.md](../docs/firmware-architecture.md)。

## 文件

| 路径 | 作用 |
| --- | --- |
| `platformio.ini` | 锁定 `espressif32@6.9.0`（arduino-esp32 2.0.17），只依赖 core 自带库 |
| `include/config.h` | **所有硬件参数**：引脚、脉宽、硬/软限位、速度与加速度、热模型、BPM、Wi-Fi |
| `include/axis.h` / `src/axis.cpp` | 单关节：标定映射、限位、梯形速度规划、热保护、急停锁存 |
| `include/sequencer.h` / `src/sequencer.cpp` | BPM → 两轴目标角度，预设动作关键帧 |
| `include/webui.h` | 内嵌控制页（flash 内，不依赖 LittleFS/CDN） |
| `src/main.cpp` | Wi-Fi 起网、HTTP 路由、回零、断流保护、状态 JSON |

## 引脚

| 信号 | GPIO | 说明 |
| --- | --- | --- |
| 水平舵机 PWM | GPIO3 | LEDC ch0，50Hz |
| 俯仰舵机 PWM | GPIO4 | LEDC ch1，50Hz |
| 急停按钮 | GPIO10 | 内部上拉，另一端接 GND，低电平触发 |
| 5V / GND | 5V / GND | 由 5V 动力轨供电 |
| USB-C | — | 烧录与串口 |

GPIO2/8/9 是 strapping 脚，本设计不接任何负载。

## 出厂默认

| 项目 | 值 |
| --- | --- |
| 水平软限位 / 硬限位 | ±60° / ±85° |
| 俯仰软限位 / 硬限位 | -12°…32° / -18°…45° |
| 速度上限 | 水平 100°/s，俯仰 70°/s，全局 120°/s |
| 加速度上限 | 600°/s² |
| 脉宽范围 | 500–2500µs（50Hz） |
| BPM | 40–160，默认 90 |
| 回零速度 | 25°/s，12s 超时 |

改参数只改 `include/config.h`，不要改业务逻辑。
