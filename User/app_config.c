/*
 * app_config.c —— 全局共享标志的实际定义
 */
#include "app_config.h"

/* 各任务运行次数 */
volatile uint32_t g_runCnt[5];

/* RGB 闪烁开关 / 蜂鸣器开关 */
volatile uint8_t g_led_run;
volatile uint8_t g_beep_on;

/* 七彩表：共阳极 RGB，数值为 PWM 占空比（0=最亮，255=灭） */
const uint8_t rainbow[7][3] =
{
    {255u,  0u,  0u}, {255u,128u,  0u}, {255u,255u,  0u}, {  0u,255u,  0u},
    {  0u,255u,255u}, {  0u,  0u,255u}, {128u,  0u,255u}
};
