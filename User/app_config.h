/*
 * app_config.h —— 全局共享标志 / 任务参数配置
 *
 * 五个任务之间共享的状态集中在这里用 extern 声明，
 * 实际定义在 app_config.c，避免分散到各 task 文件导致重复定义。
 */
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* 调度节拍换算：configTICK_RATE_HZ=100 -> 1 tick=10ms */
#define TASK_SLICE_MS  10UL
#define LED_HALF_MS    500UL
#define LED_STEP_TICKS (LED_HALF_MS / TASK_SLICE_MS)   /* 50 次 = 500ms */
#define STAT_TICKS     (1000UL / TASK_SLICE_MS)        /* 100 次 = 1s */
#define DHT_TICKS      (2000UL / TASK_SLICE_MS)        /* 200 次 = 2s */
#define TASK_PRIO      (tskIDLE_PRIORITY + 3)

/* 任务栈深度 */
#define STK_LED   128
#define STK_BEEP  128
#define STK_KEY   128
#define STK_UART  192
#define STK_DHT11 256

/* 任务入口声明 */
extern void vLEDTask(void *pv);
extern void vBeepTask(void *pv);
extern void vKeyTask(void *pv);
extern void vUartTask(void *pv);
extern void vDHT11Task(void *pv);

/* 七色彩虹表（bsp_led.c 定义，led_task.c 使用） */
extern const uint8_t rainbow[7][3];

/* 各任务获得运行的次数（uart 任务打印用） */
extern volatile uint32_t g_runCnt[5];

/* RGB 闪烁开关 / 蜂鸣器开关（key、uart 写；led、beep 任务读） */
extern volatile uint8_t g_led_run;
extern volatile uint8_t g_beep_on;

/* 串口发送：供各任务打印 */
extern void uart_puts(const char *s);
extern void uart_put_u32(uint32_t v);

#endif /* __APP_CONFIG_H */
