/*
 * bsp_dht11.h —— DHT11 温湿度传感器（OUT 在 PE6 或 PE4，自动识别）
 */
#ifndef __BSP_DHT11_H
#define __BSP_DHT11_H

#include <stdint.h>

extern uint32_t g_dht_sel;         /* 0=PE6  1=PE4 */

void DHT11_Init(void);
/* 读一次，先试当前引脚再试另一个；成功返回 1，buf[5] 存放数据 */
uint8_t DHT11_Read(uint8_t *buf);
const char *DHT11_PortName(void);  /* 返回当前引脚说明字符串 */

#endif /* __BSP_DHT11_H */
