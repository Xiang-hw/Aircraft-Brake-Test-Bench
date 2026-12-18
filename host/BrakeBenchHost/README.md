# BrakeBenchHost — 小型飞机刹车模拟台架 PC 上位机

面向 `BrakeBenchFirmware (v0.2+)` 的本地 Web 控制台上位机（Python 3.12 + pyserial + 零外网依赖前端 UI）。

## 启动方式

* **双击**：直接运行本目录下的 `启动上位机.bat`，将自动启动后端并在浏览器打开 `http://127.0.0.1:8765`。
* **命令行**：
  ```powershell
  py "d:\ESP-32学习开发\BrakeBenchHost\server.py"
  ```

## 核心功能

1. **串口连接与自动心跳保活**：自动扫描 COM 口、默认 115200 bps 连接、开启 10 Hz (`100 ms`) 实时遥测流，并可手动关闭自动心跳来验收下位机超时撤能保护。
2. **航空台架风格安全控制**：醒目的 `DISARMED / ARMED / FAULT_LATCHED` 状态灯、硬件保护链指示灯（`HW_ARMED / NFAULT / ESTOP / BLD_ALM`）、主循环耗时与 200 ms 看门狗负载条、大号红色 `STOP / DISARM` 与 `CLEAR_FAULT`。
3. **三路执行器可视化控制**：BLD-300B 调速/启停/换向/快停、机轮电刹 0–100%（1000–2000 µs）、电动推杆定时点动与 10% 工作制实时冷却进度条。
4. **4 通道实时曲线 & 试验 CSV 存盘**：离线 Canvas 自绘曲线（RPM、推杆力 `F_PUSH`、实测/估算轮间力、胎温），录制文件自动写入 `logs/` 目录，顶部带试验编号、固件版本、接线版本与标定参数元信息，UTF-8 BOM 编码支持 Excel 直接打开。
5. **一键标定与裸板仿真联调**：支持 `STATIC / DYNAMIC` 模式切换、`TARE`、`CAL`、`MODEL a b` 写入 NVS，以及在 `BARE_SIM` 模式下直接通过界面模拟故障与传感器动态波形。
