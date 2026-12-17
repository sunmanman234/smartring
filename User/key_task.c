/*
 * key_task.c —— 按键任务
 * EXTI 中断只置 g_req_k1/g_req_k2 标志，消抖与动作在这里完成。
 */
#include "app_config.h"
#include "bsp_reg.h"
#include "bsp_exti.h"
#include "key_task.h"

void vKeyTask(void *pv)
{
    (void)pv;
    for (;;)
    {
        g_runCnt[2]++;
        if (g_req_k1 != 0u)
        {
            g_req_k1 = 0u;
            vTaskDelay(pdMS_TO_TICKS(20));              /* 20ms 消抖 */
            if ((GPIOA->IDR & KEY1_PIN) != 0UL)
                g_led_run = (g_led_run != 0u) ? 0u : 1u;   /* 交给 LED 任务执行 */
            EXTI->PR = EXTI0_LINE;
            EXTI->IMR |= EXTI0_LINE;
        }
        if (g_req_k2 != 0u)
        {
            g_req_k2 = 0u;
            vTaskDelay(pdMS_TO_TICKS(20));
            if ((GPIOC->IDR & KEY2_PIN) != 0UL)
                g_beep_on = (g_beep_on != 0u) ? 0u : 1u;   /* 交给蜂鸣器任务执行 */
            EXTI->PR = EXTI13_LINE;
            EXTI->IMR |= EXTI13_LINE;
        }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
}
