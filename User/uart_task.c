/*
 * uart_task.c —— 串口任务
 * 命令：1 LED开 2 LED关 3 蜂鸣器开 4 蜂鸣器关 0 全关
 * 每秒打印 [RR-10ms] 各任务运行次数，验证公平轮转。
 */
#include "app_config.h"
#include "bsp_usart.h"
#include "uart_task.h"

void vUartTask(void *pv)
{
    uint32_t tick = 0UL;
    (void)pv;
    for (;;)
    {
        g_runCnt[3]++;
        while (g_cmd_tail != g_cmd_head)
        {
            uint8_t c = g_cmd_buf[g_cmd_tail];
            g_cmd_tail++;
            if (g_cmd_tail >= CMD_BUF_SIZE) g_cmd_tail = 0UL;
            if      (c == (uint8_t)'1') g_led_run = 1u;          /* LED 开 */
            else if (c == (uint8_t)'2') g_led_run = 0u;          /* LED 关 */
            else if (c == (uint8_t)'3') g_beep_on = 1u;          /* 蜂鸣器开 */
            else if (c == (uint8_t)'4') g_beep_on = 0u;          /* 蜂鸣器关 */
            else if (c == (uint8_t)'0') { g_led_run = 0u; g_beep_on = 0u; }
        }
        tick++;
        if (tick >= (uint32_t)STAT_TICKS)
        {
            tick = 0UL;
            uart_puts("[RR-10ms] LED=");  uart_put_u32(g_runCnt[0]);
            uart_puts(" BEEP=");          uart_put_u32(g_runCnt[1]);
            uart_puts(" KEY=");           uart_put_u32(g_runCnt[2]);
            uart_puts(" UART=");          uart_put_u32(g_runCnt[3]);
            uart_puts(" DHT11=");         uart_put_u32(g_runCnt[4]);
            uart_puts("\r\n");
        }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
}
