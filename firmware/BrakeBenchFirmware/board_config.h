#pragma once

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// 固件版本与运行模式配置
// ============================================================================
#define FW_VERSION "v0.3.0-bench"

// 0 = 独立裸 ESP32-S3 开发板仿真模式（内部模拟 P13/P15 硬件锁存与保护链）
// 1 = 插入 V2 制造复核版底板后的真实硬件模式
#ifndef USE_V2_BOARD_HW
#define USE_V2_BOARD_HW 1
#endif

// 1 = 启用 ESP32-S3 BLE 5.0 无线透传通道（与 USB 串口双通道共存）
#ifndef ENABLE_BLE_LINK
#define ENABLE_BLE_LINK 1
#endif

// ============================================================================
// V2 制造复核版底板 GPIO 统一映射表
// 来源：Connector_Pinout.csv + ESP32-S3-SCH.pdf (ESP32-S3-COREBOARD V1.4)
// 注意：已避开 N16R8 Octal PSRAM (GPIO35/36/37) 与 Strapping (GPIO0/3/45/46)
// ============================================================================
namespace Pins {
// 飞轮电机驱动 (BLD-300B, 经光耦/MOS继电器隔离)
constexpr uint8_t kBldPwm = 4;        // J1.4  -> 2 kHz PWM (1~3 kHz)
constexpr uint8_t kBldEn = 5;         // J1.5  -> 经 U1404(ACT_ARMED) 门控 -> KAQY212
constexpr uint8_t kBldDir = 6;        // J1.6  -> KAQY212 (断开正转, 接通反转)
constexpr uint8_t kBldBrk = 7;        // J1.7  -> KAQY212 (接通快停, 禁止代替机轮电刹)
constexpr uint8_t kBldAlm = 14;       // J1.20 <- H11L1M 隔离报警反馈

// 电动推杆驱动 (L6203)
constexpr uint8_t kActEn = 10;        // J1.16 -> 经 U1404(ACT_ARMED) 门控 (首调 R309 不装)
constexpr uint8_t kActDir = 11;       // J1.17 -> 推杆换向 (经 U1403 生成互补方向)

// 硬件运行许可与保护链 (P13 / P15)
constexpr uint8_t kActNsleep = 12;    // J1.18 -> 高有效; 拉低立即异步清零硬件许可锁存器
constexpr uint8_t kActNfault = 13;    // J1.19 <- 低有效(开漏线与): 欠压/看门狗/过流均拉低
constexpr uint8_t kWdi = 39;          // J2.9  -> TPS3431 独立看门狗喂狗脚 (超时 ~200 ms)
constexpr uint8_t kArmReq = 38;       // J2.10 -> 硬件许可时钟, 必须产生新的上升沿 (0->1)
constexpr uint8_t kActArmed = 47;     // J2.17 <- 回读 74HC74 锁存器许可状态 (1=允许运行)
constexpr uint8_t kEstopSense = 42;   // J2.6  <- 急停回路状态检测

// 独立机轮电刹 (50 Hz, 1~2 ms, 无信号无刹车)
constexpr uint8_t kBrakeRcSig = 2;    // J2.5  -> 经 U8 转 5V 输出至 J8/J81

// 飞轮正交编码器 (v0.2 接入, 先保留统一引脚定义)
constexpr uint8_t kEncA = 8;          // J1.12 <- PCNT A相
constexpr uint8_t kEncB = 9;          // J1.15 <- PCNT B相

// 双路力采集 HX711 (v0.2 接入)
constexpr uint8_t kHxPushDt = 16;     // J1.9
constexpr uint8_t kHxPushSck = 17;    // J1.10
constexpr uint8_t kHxContactDt = 18;  // J1.11
constexpr uint8_t kHxContactSck = 21; // J2.18

// 橡胶胎面红外测温 JX90614 (v0.2 接入, 7位 I2C 地址 0x7F)
constexpr uint8_t kTempScl = 41;      // J2.7
constexpr uint8_t kTempSda = 40;      // J2.8
}  // namespace Pins

// ============================================================================
// 外部输入有效极性配置（插底板 P4/P6 实测后如极性相反，仅需改此处）
// ============================================================================
namespace Polarity {
constexpr bool kActNfaultActiveLow = true;   // 原理图确认：故障时开漏拉低
constexpr bool kActArmedActiveHigh = true;   // 原理图确认：74HC74 1Q 高电平为已许可
constexpr bool kEstopActiveLow = true;       // 待 P4 实测确认：默认急停断开/拉低为触发
constexpr bool kBldAlmActiveLow = false;     // 2026-12-17 实测确认：空闲+5V使U507导通拉低GPIO14(0=正常)，报警拉低J5.7或隔离失电时GPIO14变高(1=报警)
}  // namespace Polarity

// ============================================================================
// 关键时序、波形与安全保护参数
// ============================================================================
namespace Config {
constexpr uint32_t kSerialBaud = 115200;

// 看门狗与硬件锁存时序
constexpr uint32_t kWdiToggleIntervalMs = 60;   // TPS3431 超时 ~200 ms，60 ms 翻转留足余量
constexpr uint32_t kArmPulseWidthMs = 10;       // ARM_REQ 上升沿脉宽
constexpr uint32_t kArmVerifyTimeoutMs = 50;    // 发出 ARM_REQ 后等待 ACT_ARMED 置位上限

// 上位机通信会话超时（仅在 ARMED 状态下超时才自动退回 DISARMED）
constexpr uint32_t kDefaultSessionTimeoutMs = 5000;
constexpr uint32_t kMinSessionTimeoutMs = 1000;
constexpr uint32_t kMaxSessionTimeoutMs = 60000;

// BLD-300B 飞轮驱动 PWM 参数
constexpr uint32_t kBldPwmFreqHz = 2000;        // 1~3 kHz 范围，沿用已验证的 2 kHz
constexpr uint8_t kBldPwmBits = 10;             // 0..1023

// 独立机轮电刹 RC 脉冲参数 (50 Hz, 周期 20000 us, 1000~2000 us 对应 0~100%)
constexpr uint32_t kBrakeRcFreqHz = 50;
constexpr uint8_t kBrakeRcBits = 14;            // 0..16383 (分辨率约 1.22 us/step)
constexpr uint32_t kBrakeRcPeriodUs = 20000;
constexpr uint32_t kBrakeRcMinUs = 1000;        // 0% 释放态
constexpr uint32_t kBrakeRcMaxUs = 2000;        // 100% 满制动指令

// 电动推杆安全约束 (行程 10 mm, 4 mm/s -> 满行程约 2.5 s; 工作制 10%)
constexpr uint32_t kActDefaultJogMs = 500;      // 默认点动时长
constexpr uint32_t kActMaxSingleRunMs = 3000;   // 单次最长连续运行上限
constexpr uint32_t kActDirDeadtimeMs = 100;     // 换向死区保护
constexpr uint32_t kActCoolRatio = 9;           // 10% 工作制：运行 T 后强制冷却 9*T

// 默认遥测周期
constexpr uint32_t kDefaultStreamPeriodMs = 200;

// 编码器参数 (YT06-OP-1000B: 1000 PPR * 4倍频 = 4000 计数/圈)
constexpr int32_t kEncPulsesPerTurn = 1000;
constexpr int32_t kEncCountsPerTurn = kEncPulsesPerTurn * 4;
constexpr int32_t kEncCounterLimit = 30000;
constexpr uint32_t kEncGlitchFilterNs = 1000;
constexpr uint32_t kEncSampleIntervalMs = 50;   // 50 ms 窗口，兼顾低速分辨率与制动减速曲线

// HX711 双路力采集参数 (默认 10 SPS -> 约 100 ms/样本)
constexpr uint32_t kHxStaleTimeoutMs = 500;     // 超过 500 ms 无新样本标记为过期/无效

// JX90614 红外测温参数 (精讯畅通/NSA3300 协议，非 MLX90614)
constexpr uint8_t kJxI2cAddr = 0x7F;            // 7位地址 (8位写 0xFE / 读 0xFF)
constexpr uint32_t kJxI2cClockHz = 100000;      // 100 kHz 标准模式
constexpr uint16_t kJxI2cTimeoutMs = 15;        // 短超时，防止总线无应答阻塞 200 ms 看门狗
constexpr uint32_t kJxSampleIntervalMs = 250;   // 250 ms 读取周期
constexpr uint32_t kJxReinitIntervalMs = 2000;  // 通信失败后每 2 s 尝试重初始化
constexpr uint32_t kJxStaleTimeoutMs = 1500;    // 超过 1.5 s 无有效读数标记为过期

// BLE 5.0 无线透传参数 (Nordic UART Service)
constexpr const char* kBleDeviceName = "ESP32-BrakeBench";
constexpr const char* kBleServiceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kBleCharRxUuid  = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kBleCharTxUuid  = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr uint16_t kBlePreferredMtu = 247;
}  // namespace Config
