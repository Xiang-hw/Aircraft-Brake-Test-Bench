# 05 · ESP32-S3 固件、BLE 5.0 双通道与 Web 上位机实测分析

## 1. 固件架构（`BrakeBenchFirmware v0.3.0-bench`）

固件采用模块化 C++ 分层设计，所有硬件引脚、极性与时序集中于 `board_config.h`：

| 模块文件 | 核心职责 | 关键工程约束 |
|---|---|---|
| `board_config.h` | GPIO 映射、有效极性、时序与 BLE UUID | 避开 N16R8 OPI PSRAM（GPIO35/36/37）与 Strapping 引脚；`USE_V2_BOARD_HW` 切换仿真/实板 |
| `safety_fsm.cpp` | `INIT / DISARMED / ARMED / FAULT_LATCHED` 状态机 | 60 ms 喂狗、5 s 会话超时自动撤能、故障锁存不自启、实时统计 `max_loop_us` |
| `actuators.cpp` | BLD 2 kHz PWM、机轮电刹 50 Hz RC、L6203 推杆 | 推杆单次 ≤ 3 s、换向死区 100 ms、10% 工作制（运行 `T` 冷却 `9T`） |
| `sensors.cpp` | PCNT 测速 + 双 HX711 力采集 + JX90614 红外测温 | 全非阻塞轮询；JX90614 I²C (`0x7F`) 超时限定 15 ms，防止阻塞 200 ms 硬看门狗 |
| `ble_link.cpp` | BLE 5.0 Nordic UART Service（MTU 247） | 环形队列收发，**BLE 断连瞬间触发 `safety_disarm("BLE_DISCONNECT")`** |
| `cli_telemetry.cpp` | 统一文本命令解析 + CSV 遥测流 + NVS 标定存取 | 同时服务 USB 串口与 BLE 无线通道，支持 `TARE / CAL / MODEL / MODE / STREAM` |

## 2. 零外网依赖 Web 测控上位机（`BrakeBenchHost`）

上位机位于 [`host/BrakeBenchHost/`](../host/BrakeBenchHost/)，后端基于 Python 标准库 `ThreadingHTTPServer` + `pyserial` + `bleak`（独立 `asyncio` 线程），前端为纯原生 HTML/CSS/Canvas（零 CDN 依赖，实验室断网可用）：
- **双通道热切换**：支持 USB 串口（115200 bps）与 BLE 5.0（`ESP32-BrakeBench`）一键扫描连接；监听 `0.0.0.0:8765`，手机与 PC 均可在局域网浏览器操作。
- **航空台架安全面板**：`DISARMED / ARMED / FAULT_LATCHED` 状态灯、硬件保护链指示灯（`HW_ARMED / NFAULT / ESTOP / BLD_ALM`）、200 ms 看门狗负载条、可手动关闭自动心跳以验收下位机超时撤能。
- **试验数据录制**：自动以 UTF-8 BOM 编码写入 CSV，文件头完整记录试验编号、连接通道、固件版本、接线基线与两路力标定/拟合参数，Excel 打开零乱码。

## 3. 实测数据拆解

### 3.1 `TRIAL_001` 真实台架 BLE 5.0 全流程实测（2026-12-18）
原始日志：[`tests/logs/TRIAL_001_20261218_130942.csv`](../tests/logs/TRIAL_001_20261218_130942.csv)

![TRIAL_001 Telemetry](../assets/charts/trial_001_full_run.svg)

| 阶段时间窗 | 操作与系统状态 | 实测关键读数 |
|---|---|---|
| `0.0 → 2.4 s` | 上位机下发 `ARM` 指令 | `state: DISARMED → ARMED`，硬件回读 `hw_armed=1` |
| `13.2 → 15.8 s` | 推杆复位测试 | 自动经过 `DEADTIME`（100 ms 死区）进入 `RET` 并停止 |
| `25.9 → 38.2 s` | BLD-300B 阶梯升速（PWM `20% → 63%`） | 飞轮转速平稳爬升至 **1979.05 RPM** |
| `46.9 → 65.9 s` | 推杆分段伸出加载（`EXT`） | 推杆侧力 `F_PUSH` 稳定至 **6.34 N**（峰值 **8.02 N**） |
| `73.1 → 74.4 s` | 关闭 BLD 使能，飞轮自由滑行 | 转速自然衰减 `1487.33 → 1363.75 RPM` |
| `74.4 → 78.0 s` | 机轮电刹阶梯制动（`50% → 100%`） | `1080.21 RPM (76s) → 152.24 RPM (77s) → 0.00 RPM (78s)`，**约 2.0 s 彻底刹停** |
| **全程 92.9 s** | BLE 5.0 无线 10 Hz 连续录制（930 帧） | **`faults=NONE`**，`max_loop_us=24930 µs`（24.93 ms） |

### 3.2 五步静态配对标定验证
原始日志：[`tests/logs/STATIC_CAL_5STEP_20261211_162340.csv`](../tests/logs/STATIC_CAL_5STEP_20261211_162340.csv)

![Static Calibration](../assets/charts/static_cal_5step.svg)

上位机内置最小二乘拟合模块输出模型 `F_CONTACT_EST = 0.863072 × F_PUSH + 1.541530`（$R^2 = 0.999935$，最大残差 $0.238\text{ N}$），一键下发 `MODEL` 指令持久化写入 ESP32 NVS。
