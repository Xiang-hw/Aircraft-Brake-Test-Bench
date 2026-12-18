# 04 · ESP32-S3 XMC Flash (`0x207018`) Bootloader 底层排查复盘

## 1. 问题背景与现象

在 V2 底板联调阶段，将 Arduino-ESP32 编译的固件烧录至 ESP32-S3 N16R8 核心板后，出现以下底层启动异常：
- `esptool` 串口擦写与校验（MD5 verify）均显示成功；
- 硬复位后串口无业务日志输出，或停留在二级 Bootloader 启动阶段反复重启，无法跳转至 `app_main` / `setup()`。

## 2. 底层根因定位

通过 `esptool` 读取片外 SPI Flash JEDEC ID，确认为武汉新芯 **XMC 16 MB Flash（JEDEC ID: `0x207018`）**：
1. **Flash 识别与模式差异**：部分批次的 ESP32-S3 N16R8 模组采用 XMC `0x207018` Flash 颗粒，其状态寄存器配置与高速四线（QIO）初始化时序与 Arduino-ESP32 默认打包的通用二级 Bootloader 存在兼容差异。
2. **默认烧录流覆盖风险**：直接使用 `arduino-cli compile --upload` 时，工具链会自动把默认通用 `bootloader.bin` 烧写到 `0x0`，覆盖掉适配 XMC `0x207018` 的启动引导程序。

## 3. 修复方案与工程固化

### 3.1 定制修复版二级 Bootloader
基于对应 ESP-IDF 引导源码针对 XMC `0x207018` 与 `DIO @ 80 MHz` 模式重新编译二级 Bootloader，生成并归档修复镜像：
- [`firmware/BrakeBenchFirmware/xmc_bootloader_fix/bootloader_xmc_207018.bin`](../firmware/BrakeBenchFirmware/xmc_bootloader_fix/bootloader_xmc_207018.bin)（18,736 Bytes）

### 3.2 标准化一键编译与烧录脚本
在 [`firmware/BrakeBenchFirmware/flash_v2_xmc207018.ps1`](../firmware/BrakeBenchFirmware/flash_v2_xmc207018.ps1) 中将编译与烧录拆分为两个受控阶段，避免误烧默认 Bootloader：

1. **编译阶段**：强制锁定 FQBN 中的 `FlashMode=dio`、`FlashSize=16M`、`PartitionScheme=app3M_fat9M_16MB`、`PSRAM=opi`，输出分区表与业务应用镜像。
2. **分地址精确烧录阶段**：调用 `esptool` 将 4 个分区镜像写入精确偏移地址：

| Flash 地址 | 烧录镜像 | 说明 |
|---|---|---|
| `0x0000` | `bootloader_xmc_207018.bin` | **XMC `0x207018` 定制 DIO 80 MHz 二级 Bootloader** |
| `0x8000` | `BrakeBenchFirmware.ino.partitions.bin` | 16 MB 分区表（`app3M_fat9M_16MB`） |
| `0xe000` | `boot_app0.bin` | OTA 数据初始化段 |
| `0x10000` | `BrakeBenchFirmware.ino.bin` | 主业务固件 |

## 4. 验证结论

采用该修复版 Bootloader 与 `flash_v2_xmc207018.ps1` 后：
- `StageB3_ProtectionTest` 保护链自检固件与 `BrakeBenchFirmware v0.3.0-bench` 完整台架固件均实现 **100% 稳定冷启动与硬复位**；
- OPI PSRAM、NVS 断电标定存储、BLE 5.0 协议栈与 10 Hz 持续遥测在 V2 实板上连续稳定运行无重启。
