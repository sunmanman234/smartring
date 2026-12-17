/*
 * led_task.c —— LED 任务
 * 标准写法：做事 -> vTaskDelay(10ms) -> 下一个同级任务。
 * 本任务全权管理闪烁状态机；开灯立即亮红，之后亮500ms/灭500ms换色。
 */
#include "app_config.h"
#include "bsp_led.h"
#include "led_task.h"

void vLEDTask(void *pv)
{
    uint32_t step = 0UL;
    uint32_t color_idx = 0UL;
    uint8_t lit = 0u;
    uint8_t prev_run = 0u;
    (void)pv;
    for (;;)
    {
        g_runCnt[0]++;
        if ((g_led_run != 0u) && (prev_run == 0u))      /* 刚打开：立即点亮红色 */
        {
            step = 0UL; color_idx = 0UL; lit = 1u;
            LED_SetRGB(rainbow[0][0], rainbow[0][1], rainbow[0][2]);
        }
        else if (g_led_run == 0u)                       /* 关闭：熄灭并复位 */
        {
            step = 0UL; lit = 0u;
            LED_SetRGB(0u, 0u, 0u);
        }
        else if (lit != 0u)                             /* 亮相位到时 -> 熄灭 */
        {
            step++;
            if (step >= (uint32_t)LED_STEP_TICKS)
            {
                step = 0UL; lit = 0u;
                LED_SetRGB(0u, 0u, 0u);
            }
        }
        else                                            /* 灭相位到时 -> 换下一色点亮 */
        {
            step++;
            if (step >= (uint32_t)LED_STEP_TICKS)
            {
                step = 0UL; lit = 1u;
                color_idx++;
                if (color_idx >= 7UL) color_idx = 0UL;
                LED_SetRGB(rainbow[color_idx][0], rainbow[color_idx][1], rainbow[color_idx][2]);
            }
        }
        prev_run = g_led_run;
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));       /* 让出 CPU 10ms */
    }
}
