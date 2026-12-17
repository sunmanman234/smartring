/*
 * beep_task.c —— 蜂鸣器任务
 */
#include "app_config.h"
#include "bsp_beep.h"
#include "beep_task.h"

void vBeepTask(void *pv)
{
    uint8_t applied = 0xFFu;
    (void)pv;
    for (;;)
    {
        g_runCnt[1]++;
        if (g_beep_on != applied) { applied = g_beep_on; BEEP_Set(applied); }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
}
