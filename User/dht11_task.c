/*
 * dht11_task.c —— DHT11 任务
 * 每 2s 读一次；读取期间用 vTaskSuspendAll 挂起调度（不关中断）保护单总线时序。
 */
#include "app_config.h"
#include "bsp_dht11.h"
#include "bsp_usart.h"
#include "dht11_task.h"

static uint32_t s_shown_sel = 0xFFFFFFFFUL;

static void dht_print_value(const uint8_t *d)
{
    uint8_t temp_dec = (uint8_t)(d[3] & 0x7FU);
    uart_puts("[DHT11] TEMP: ");
    if ((d[3] & 0x80u) != 0u) uart_puts("-");
    uart_put_u32(d[2]); uart_puts("."); uart_put_u32(temp_dec);
    uart_puts(" C   HUMI: ");
    uart_put_u32(d[0]); uart_puts("."); uart_put_u32(d[1]);
    uart_puts(" %RH\r\n");
}

void vDHT11Task(void *pv)
{
    uint32_t tick = 0UL;
    uint8_t d[5];
    (void)pv;
    for (;;)
    {
        g_runCnt[4]++;
        tick++;
        if (tick >= (uint32_t)DHT_TICKS)
        {
            tick = 0UL;
            vTaskSuspendAll();               /* 只挂起任务切换，中断照常响应 */
            if (DHT11_Read(d) != 0u)
            {
                if (g_dht_sel != s_shown_sel)
                {
                    uart_puts(DHT11_PortName());
                    s_shown_sel = g_dht_sel;
                }
                dht_print_value(d);
            }
            else
            {
                uart_puts("[DHT11] ERROR: no data on PE6/PE4\r\n");
            }
            xTaskResumeAll();
        }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
}
