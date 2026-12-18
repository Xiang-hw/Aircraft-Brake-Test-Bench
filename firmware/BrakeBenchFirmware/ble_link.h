#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

void ble_link_init();
void ble_link_update();

bool ble_link_is_connected();

// 从线程安全环形缓冲区读取上位机通过 BLE 发来的字节
int ble_link_available();
int ble_link_read();

// 向已连接的 BLE 上位机发送数据（按 MTU 自动分片，未连接时零开销返回）
void ble_link_send(const char* data, size_t len);
