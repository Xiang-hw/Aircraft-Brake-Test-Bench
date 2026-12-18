#include <Arduino.h>

#include "actuators.h"
#include "ble_link.h"
#include "board_config.h"
#include "cli_telemetry.h"
#include "safety_fsm.h"
#include "sensors.h"

void setup() {
  // 1. 最先初始化执行器为安全禁止态，再初始化保护链与看门狗
  actuators_init();
  safety_init();

  // 2. 初始化传感器外设并加载 NVS 标定参数
  sensors_init();

  // 3. 初始化 USB 串口与 BLE 5.0 无线双通道
  cli_init();
  ble_link_init();
  delay(100);
  cli_print_banner();
  cli_print_status();
}

void loop() {
  const uint32_t loop_start_us = micros();

  // 保护链与看门狗优先级最高，通信与传感器绝不得阻塞安全状态机
  safety_update();
  actuators_update();
  sensors_update();
  ble_link_update();
  cli_update();

  const uint32_t elapsed_us = micros() - loop_start_us;
  safety_record_loop_us(elapsed_us);
}
