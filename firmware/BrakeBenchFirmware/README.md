# BrakeBenchFirmware (v0.2 完整模块版)

基于 ESP32-S3 N16R8 与 V2 制造复核版底板（`100mm四层板_制造复核_20261201`）构建的小型飞机刹车模拟台架固件，现已集成全部核心控制与采集模块：
- 安全状态机与硬件保护链（`WDI` 60 ms 喂狗、`ACT_NSLEEP`、`ARM_REQ` 上升沿锁存、心跳超时、故障锁存不自启）
- 三路执行器（BLD-300B 2 kHz PWM、机轮电刹 50 Hz 1–2 ms RC、推杆 L6203 10% 工作制与换向死区）
- 飞轮正交编码器测速（PCNT 四倍频，50 ms 窗口，抗 32 位边界回绕）
- 双路非阻塞 HX711 力采集（`F_PUSH` / `F_CONTACT` 独立时间戳、NVS 断电保存标定、静态配对 / 动态估算 `F_CONTACT_EST`）
- 橡胶胎面红外测温（JX90614 I²C `0x7F` 非阻塞只读驱动，温升/最高温统计与断线无效标记）

## 1. 模式切换

在 `board_config.h` 中通过宏切换：
- `#define USE_V2_BOARD_HW 0`（当前默认）：**独立裸开发板仿真模式**。支持串口 `SIM` 注入故障与模拟传感器数据。
- `#define USE_V2_BOARD_HW 1`：**V2 真实底板模式**。读取真实保护链与外部传感器。

## 2. 精确编译与烧录命令（ESP32-S3 N16R8 + CH343P USB1 口）

```powershell
$CLI = "d:\ESP-32学习开发\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
$FQBN = "esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,CDCOnBoot=default,USBMode=hwcdc"

# 编译并直接烧录（推荐，避免误烧旧缓存）
& $CLI compile --upload -p COM7 --fqbn $FQBN "d:\ESP-32学习开发\BrakeBenchFirmware"
```

## 3. 传感器标定与动态估算命令速查

- `SENSORS`：查看编码器、双路力、红外温度实时值与新鲜度。
- `CAL_SHOW`：查看 NVS 中保存的两路零点、比例系数及动态估算模型。
- `TARE PUSH` / `TARE CONTACT`：以当前有效原始值清零并写入 NVS。
- `CAL PUSH <counts_per_N>` / `CAL CONTACT <counts_per_N>`：设置比例系数并写入 NVS。
- `MODEL <a> <b>`：设置动态估算模型 `F_CONTACT_EST = a * F_PUSH + b` 并写入 NVS。
- `MODE STATIC` / `MODE DYNAMIC`：切换静态配对模式 / 动态估算模式。
- `STREAM 1 200`：按 200 ms 周期输出完整 CSV 遥测流（`STREAM 0` 关闭）。
