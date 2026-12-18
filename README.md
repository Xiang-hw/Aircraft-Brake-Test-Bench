# ESP32-S3 小型飞机刹车模拟测试台架（全链路开源作品集）

> 从 **SolidWorks 机械总装** → **100×100 mm 四层 PCB 制造复核与首板冷态验收** → **TPS3431 + 74HC74 硬件安全锁存链验证** → **ESP32-S3 XMC Flash (`0x207018`) Bootloader 底层修复** → **ESP32-S3 实时固件 (`v0.3.0-bench`)** → **USB + BLE 5.0 双通道 Web 测控上位机实测** 的端到端机电一体化工程实践与技术复盘。

![MCU](https://img.shields.io/badge/MCU-ESP32--S3%20N16R8-blue)
![PCB](https://img.shields.io/badge/PCB-100x100mm%204--Layer%20DRC%200-brightgreen)
![Safety](https://img.shields.io/badge/Safety-TPS3431%20WDT%20%2B%2074HC74%20Latch-red)
![Link](https://img.shields.io/badge/Telemetry-USB%20Serial%20%2B%20BLE%205.0-blueviolet)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

---

## 一、项目概览与核心指标

本项目构建了一套面向航空地面制动原理研究的**小型飞机刹车模拟测试台架**：由明纬 24 V 电源与 BLD-300B 无刷驱动带动机械飞轮升速以模拟飞机着陆动能，电动推杆驱动刹车轮小车压向飞轮实现接触加载，独立机轮电刹控制器施加 50 Hz RC 制动指令，系统同步采集**飞轮转速（PCNT 正交四倍频）**、**双路压电/应变力（HX711）**与**橡胶胎面红外温度（JX90614 I²C）**，并通过 **USB / BLE 5.0 双通道**将 10 Hz 遥测实时回传至零外网依赖 Web 上位机并存盘 CSV。

| 工程维度 | 核心设计 / 实测基线 | 验证状态 |
|---|---|---|
| **机械台架** | 机械飞轮惯量模拟 + 电动推杆（24 V / 10 mm / 4 mm·s⁻¹ / 150 N）+ 独立电刹机轮小车 | SolidWorks 总装 + 实物联调通过 |
| **4 层 PCB 主板** | `99.99 × 99.99 mm`、4 层 FR-4、15 页原理图、178 器件、545 焊盘网络、原生 DRC `0 错误 / 0 未连接` | 制造复核 + 首板 16 项冷态通断通过 |
| **硬件安全锁存** | 双常闭急停（24 V 动力 + 5 V 许可）、TPS3431 独立看门狗（~200 ms）、74HC74 上升沿锁存、开漏线与 `ACT_NFAULT` | Stage B-3 专项自检 + 整机联调通过 |
| **底层 Bootloader** | 排查并修复 XMC 16 MB Flash（JEDEC ID `0x207018`）在 ESP32-S3 DIO 80 MHz 下的启动兼容性问题 | 定制 `bootloader_xmc_207018.bin` 实机通过 |
| **嵌入式固件** | `BrakeBenchFirmware v0.3.0-bench`：安全状态机、3 路执行器、PCNT/双 HX711/JX90614 非阻塞驱动、NVS 标定、BLE NUS | 真实 V2 底板实测通过（最大循环耗时 24.93 ms） |
| **Web 测控上位机** | Python `server.py` + 离线 Canvas 4 通道实时曲线 + USB/BLE 双通道 + 心跳保活 + UTF-8 BOM CSV 录制 | `TRIAL_001`（BLE 92.9 s）实测通过 |

---

## 二、全链路系统架构

```mermaid
flowchart LR
    subgraph Host["上位机层 (BrakeBenchHost)"]
        UI["Web 控制台 (离线 Canvas 曲线 / CSV 录制)"]
        SRV["Python 后端 (USB Serial + BLE 5.0 NUS)"]
        UI <--> SRV
    end

    subgraph MCU["控制核心 (ESP32-S3 N16R8 · v0.3.0-bench)"]
        FSM["安全状态机 (DISARMED / ARMED / FAULT_LATCHED)"]
        ACT["执行器控制 (BLD 2kHz / RC 50Hz / L6203 10%工作制)"]
        SEN["非阻塞采集 (PCNT / 双 HX711 / JX90614 I2C)"]
    end

    subgraph Safety["硬件安全保护链 (V2 4层底板 · 不依赖软件)"]
        ESTOP["双常闭急停 J9/J92"]
        SUP["电源监测 + 过流检测 + TPS3431 看门狗"]
        LATCH["74HC74 许可锁存 (ARM_REQ 上升沿 / ACT_NSLEEP 清零)"]
        ESTOP --> LATCH
        SUP -- "ACT_NFAULT (开漏线与)" --> LATCH
    end

    subgraph Power["隔离执行与被测对象"]
        BLD["BLD-300B 隔离驱动 (6N137 + KAQY212 + WRB0505S)"]
        PUSH["L6203 H 桥 → 24V 电动推杆"]
        BRK["独立机轮电刹 (5V 50Hz 1~2ms RC)"]
        BENCH["机械飞轮 + 刹车轮小车 + 编码器/力/红外传感器"]
    end

    SRV <== "115200 bps / BLE 10 Hz" ==> FSM
    FSM <--> Safety
    FSM --> ACT
    LATCH -- "ACT_ARMED 硬件门控 (74HC08)" --> BLD
    LATCH -- "ACT_ARMED 硬件门控 (74HC08)" --> PUSH
    ACT --> BLD & PUSH & BRK
    BLD & PUSH & BRK --> BENCH
    BENCH --> SEN --> FSM
```

---

## 三、核心视觉与实测成果展示

### 3.1 100×100 mm 四层 PCB 制造复核基线（顶面 77 件 / 底面 101 件）

| 顶面布局与走线（Top View） | 底面布局与走线（Bottom View） |
| :---: | :---: |
| ![PCB V2 Top](assets/pcb/pcb_v2_top.png) | ![PCB V2 Bottom](assets/pcb/pcb_v2_bottom.png) |

* **制造复核关键改进**：将高体积隔离电源 `U505 (WRB0505S-3WR2)` 移至底面避让 ESP32-S3 投影区；`R507` 右移 `1.016 mm`；分两轮清理 132 段重复走线/短尾与 1 颗冗余 24 V 过孔；剔除与总钻孔表 `PTH.DRL` 重复的 `Via.DRL` 子表；最终原生 DRC **0 错误、0 未连接**，首板 16 项冷态通断与隔离度实测全部通过。

### 3.2 真实台架全流程实测曲线（`TRIAL_001` · BLE 5.0 无线遥测）

![TRIAL_001 Real Bench Telemetry](assets/charts/trial_001_full_run.svg)

* **实测工况拆解**（原始数据见 [`tests/logs/TRIAL_001_20261218_130942.csv`](tests/logs/TRIAL_001_20261218_130942.csv)）：
  * `0.0 → 2.4 s`：`DISARMED` → 上位机下发 `ARM`，硬件 74HC74 锁存置位（`hw_armed=1`）。
  * `25.9 → 38.2 s`：BLD-300B 阶梯升速（PWM `20% → 63%`），飞轮转速平稳升至 **1979.05 RPM**。
  * `46.9 → 65.9 s`：电动推杆带换向死区保护伸出（`DEADTIME → EXT`），推动刹车轮与飞轮接触，推杆侧力 `F_PUSH` 上升至 **6.34 N**（峰值 **8.02 N**）。
  * `73.1 → 78.0 s`：释放电机使能进入自由滑行（1487 RPM），随后施加 **50% → 100%** 电刹指令（1500 → 2000 µs），飞轮在 **约 2.0 s 内从 1080 RPM 制动至 0 RPM 彻底刹停**。
  * **系统稳定性**：全程 92.9 s、930 条 10 Hz BLE 遥测帧零丢链、零误触发故障（`faults=NONE`），MCU 主循环最大耗时 **24.93 ms**（距 TPS3431 200 ms 硬看门狗留有 8× 安全裕度）。

### 3.3 双力传感器静态五步配对标定

![Static 5-Step Calibration](assets/charts/static_cal_5step.svg)

* 静态标定拟合公式：`F_CONTACT_EST = 0.863072 × F_PUSH + 1.541530`，决定系数 **$R^2 = 0.999935$**，最大残差 **$0.238\text{ N}$**（原始数据见 [`tests/logs/STATIC_CAL_5STEP_20261211_162340.csv`](tests/logs/STATIC_CAL_5STEP_20261211_162340.csv)）。

---

## 四、技术复盘报告导航

推荐优先阅读**一站式全链路总复盘报告**，或按专题深入对应环节：

| 文档 | 内容聚焦 |
|---|---|
| **[全链路技术复盘总报告](docs/POSTMORTEM_FULL_REPORT.md)** | **推荐入口**：串联机械、4 层 PCB、硬件锁存、XMC Bootloader、固件与上位机实测的完整工程复盘与踩坑录 |
| [01 · 系统架构与机械台架设计](docs/01-mechanical-and-system-architecture.md) | 飞轮动能模拟原理、物理量口径统一、范围取舍与 SolidWorks 总装说明 |
| [02 · 100×100 mm 四层 PCB 制造复核与冷态验收](docs/02-pcb-4layer-manufacturing-and-bringup.md) | 15 页原理图审查、DNP 互斥表、Gerber 钻孔审计、手焊净距控制与 16 项冷态实测 |
| [03 · 硬件安全锁存链与 Stage B-3 自检](docs/03-hardware-safety-latch-and-stage-b3.md) | TPS3431 看门狗、74HC74 上升沿锁存、双常闭急停、`BLD_ALM` 实测极性修正与 1 ms 边沿诊断 |
| [04 · XMC Flash (`0x207018`) Bootloader 底层排查](docs/04-xmc-flash-bootloader-troubleshooting.md) | ESP32-S3 搭载 XMC 16 MB Flash 启动异常的根因分析、定制 Bootloader 替换与一键烧录流 |
| [05 · ESP32-S3 固件、BLE 双通道与 Web 上位机实测](docs/05-firmware-ble-host-and-trial-analysis.md) | 状态机、非阻塞传感器驱动、推杆 10% 工作制保护、离线 Web 控制台与 `TRIAL_001` 数据拆解 |

---

## 五、仓库目录结构

```text
ESP32-Aircraft-Brake-Test-Bench/
├── README.md                                  # 开源作品集主页
├── LICENSE                                    # MIT License
├── assets/
│   ├── pcb/                                   # PCB 顶/底面渲染图与装配 SVG
│   └── charts/                                # 实测遥测曲线与标定拟合矢量图 (SVG)
├── docs/                                      # 全链路总复盘 + 5 篇分模块深度技术文档
├── mechanical/
│   └── Aircraft_Brake_Test_Bench.SLDASM       # SolidWorks 机械总装文件
├── hardware/
│   ├── pcb_v2_100mm_4L/                       # 100×100 mm 4层板完整制造复核包 (Gerber/BOM/坐标/epro2/审计JSON)
│   └── schematic_review/                      # 15 页审阅版原理图 PDF
├── firmware/
│   ├── BrakeBenchFirmware/                    # ESP32-S3 完整台架固件 (v0.3.0-bench, USB + BLE 5.0)
│   │   ├── xmc_bootloader_fix/                # XMC 0x207018 修复版 Bootloader 二进制
│   │   └── flash_v2_xmc207018.ps1             # 一键编译 + 定制 Bootloader 烧录脚本
│   ├── StageB3_ProtectionTest/                # 阶段 B-3 硬件保护链独立自检固件 (执行器锁死 LOW)
│   └── BringupBench/                          # 早期单模块验证工程 (ArduinoMcpTest / MotorPwmBench / EncoderSpeed)
├── host/
│   └── BrakeBenchHost/                        # Python 后端 + 零外网依赖 Web 控制台 (USB + BLE 5.0)
└── tests/
    └── logs/                                  # 真实台架试验与标定原始 CSV 日志
```

---

## 六、快速复现指南

### 1. 烧录 ESP32-S3 固件（含 XMC Flash Bootloader 修复）
```powershell
cd firmware/BrakeBenchFirmware
.\flash_v2_xmc207018.ps1 -Port COM8
```
> 若使用普通非 XMC Flash 的 ESP32-S3 N16R8 开发板，也可直接用 `arduino-cli` 按 `FlashMode=dio,FlashSize=16M,PSRAM=opi` 编译上传；若未插装 V2 底板进行桌面纯软件仿真，可在 `board_config.h` 中将 `USE_V2_BOARD_HW` 设为 `0`。

### 2. 启动 PC / 手机局域网 Web 测控上位机
```powershell
cd host/BrakeBenchHost
pip install -r requirements.txt
python server.py
```
启动后浏览器访问 `http://127.0.0.1:8765`（同局域网手机可访问 `http://<本机IP>:8765`），支持 USB 串口或 BLE 5.0（设备名 `ESP32-BrakeBench`）一键连接。

---

## 七、工程声明与证据边界

1. 本项目定位为**高校学习研究与机电一体化工程实验台架**，严禁将其描述为适航产品或航空器装机级控制器。
2. 文档中严格区分**文件/CAD 检查结论**、**首板冷态通断结论**、**仿真自检结论**与**实机联调结论**，不将静态 DRC 通过等同于整机 EMC/温升/长时可靠性认证。
3. 首次上电调试请务必遵守硬件红线：**保持 `R309` 空焊（DNP）直至保护链通过 Stage B-3 验证**，严禁跨接控制地 `GND_CTRL` 与 BLD 隔离地 `GND_DRV_ISO`，严禁将机轮电刹独立 2S 电池正极接入底板 `J8`。
