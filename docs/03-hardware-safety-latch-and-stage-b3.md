# 03 · 硬件安全锁存链与 Stage B-3 专项验证

## 1. 硬件保护链设计原则

面对 200 W 旋转飞轮与 150 N 电动推杆，系统坚持**“安全最后防线必须在硬件层闭合，不信任软件”**的设计准则：

- **独立硬件看门狗 (`U1304: TPS3431SDRBT`)**：超时窗口约 `200 ms`。ESP32-S3 必须周期性翻转 `WDI (GPIO39)`（固件实配 `60 ms` 翻转 / `120 ms` 下降沿）。一旦 MCU 死机、卡死或跑飞，`TPS3431` 自动拉低开漏线与总线 `ACT_NFAULT`。
- **多源故障开漏线与 (`ACT_NFAULT → GPIO13`)**：汇合 3.3 V / 5 V / 动力轨欠压监控（`TLV803EA30` / `TPS3808G50` / `TPS3808G01`）、推杆过流比较器（`TPS3700`，配合 `R301 = 4.7 Ω / 3 W` 标称过流阈值约 `0.303 A`）以及看门狗超时输出。
- **硬件许可锁存器 (`U1402: 74HC74`)**：
  - `ACT_NFAULT` 拉低、`ACT_NSLEEP (GPIO12)` 拉低、或急停 `J92 (SAFE_5V)` 断开，都会**立即异步清零** `74HC74`，使 `ACT_ARMED` 跌落为 0。
  - 故障消除后系统**绝不自动恢复使能**，必须由固件将 `ACT_NSLEEP` 置高并在 `ARM_REQ (GPIO38)` 上发送新的上升沿（10 ms 脉宽）才会重新锁存 `ACT_ARMED=1`。
- **硬件与门门控 (`U1404: 74HC08`)**：`BLD_EN` 与 `ACT_EN` 均经过 `ACT_ARMED` 硬件与门后才送往执行器驱动级，确保 `ACT_ARMED=0` 时即使 MCU IO 误输出高电平也无法启动电机或推杆。

## 2. Stage B-3 专项自检方法与实测结果

在接入任何动力执行器之前，编写并烧录独立自检固件 [`firmware/StageB3_ProtectionTest/StageB3_ProtectionTest.ino`](../firmware/StageB3_ProtectionTest/StageB3_ProtectionTest.ino)：
- **安全红线**：`setup()` 第一时间将全部执行器引脚（`BLD_PWM/EN/DIR/BRK`、`ACT_EN/DIR`、`BRAKE_RC_SIG`）锁死为 `OUTPUT LOW`，同时保持 `R309` 空焊。
- **1 ms 精度数字逻辑统计**：无需手持示波器表笔戳密排针脚，由 ESP32 以 1 ms 轮询记录 `ACT_NFAULT` 的高低电平脉宽、跌落次数以及 `ACT_ARMED` / `ESTOP_SENSE` 的跳变事件。

### 验证用例清单
1. **`WDI 0`（默认停狗）**：串口实时观测到 `ACT_NFAULT` 按 `TPS3431` 周期规律性拉低，证明硬件看门狗起振且开漏线与通路完好。
2. **`WDI 1`（开启喂狗）**：每 50 ms 翻转 `GPIO39`（100 ms 下降沿），`ACT_NFAULT` 稳定保持高电平无跌落。
3. **`ARM` → `DISARM`**：置高 `ACT_NSLEEP` 并触发 `ARM_REQ` 10 ms 上升沿后，回读 `ACT_ARMED=1`；执行 `DISARM` 拉低 `ACT_NSLEEP` 后，`ACT_ARMED` 在 2 ms 内清零为 `0`。
4. **死机停狗联锁测试**：在 `ACT_ARMED=1` 状态下发送 `WDI 0`，约 200 ms 后硬件看门狗拉低 `ACT_NFAULT` 并同步硬件清零 `ACT_ARMED`；恢复 `WDI 1` 后 `ACT_ARMED` 保持 `0`（验证“故障不自启”）。

## 3. 实测纠正 `BLD_ALM` 报警极性（Fail-Safe 改进）

在 2026-12-17 的 V2 实物联调中，实测 `U507 (H11L1M)` 光耦隔离报警反馈链发现：
- **空闲正常态**：隔离侧 +5 V 使 `U507` 内部光耦导通，将 `GPIO14 (BLD_ALM)` 拉低为 `0`。
- **报警或隔离电源失电态**：驱动器报警拉低 `J5.7` 或隔离电源 `U505` 失电时，`U507` 截止，`GPIO14` 被上拉翻高为 `1`。

因此将 `board_config.h` 中的 `Polarity::kBldAlmActiveLow` 修正为 `false`（高有效报警）。这一硬件特性天然具备 **Fail-Safe（故障导向安全）** 优势：即便驱动隔离供电意外掉线，MCU 也会立即捕获 `BLD_ALM` 报警并触发故障锁存。
