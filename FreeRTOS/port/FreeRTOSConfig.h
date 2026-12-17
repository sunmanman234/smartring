/*
 * FreeRTOSConfig.h —— 野火“指南者” STM32F103ZE (Cortex-M3, 72MHz)
 *
 * 关键配置：
 *   - configTICK_RATE_HZ = 100  -> 1 tick = 10ms（用户要求每项任务工作 10ms）
 *   - configUSE_TIME_SLICING = 1 -> 同优先级任务按时间片轮转
 *   - configUSE_PREEMPTION = 1   -> 抢占式调度
 * 五个任务均设为 osPRIO(3)，同级；每个时间片(10ms)轮到下一个任务运行。
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

/* 把 FreeRTOS port.c 的中断处理函数映射到 Cortex-M3 向量表实际名字。
 * 这样 port.c 提供 SysTick_Handler / PendSV_Handler / SVC_Handler，
 * 覆盖启动文件里的弱定义；用户外设中断照常使用。 */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/* ---------- 调度核心 ---------- */
#define configUSE_PREEMPTION                1   /* 抢占式 */
#define configUSE_IDLE_HOOK                 0
#define configUSE_TICK_HOOK                 0
#define configUSE_TIME_SLICING              1   /* 关键：同优先级时间片轮转 */
#define configUSE_16_BIT_TICKS              0   /* Cortex-M3 用 32 位 tick */
#define configIDLE_SHOULD_YIELD             1   /* 空闲时让出 CPU 给同级任务 */
#define configUSE_CO_ROUTINES               0
#define configUSE_TIMERS                    0
#define configUSE_MUTEXES                   1
#define configUSE_RECURSIVE_MUTEXES         0
#define configUSE_COUNTING_SEMAPHORES       0
#define configUSE_QUEUE_SETS                0
#define configUSE_TASK_NOTIFICATIONS        1
#define configUSE_TRACE_FACILITY            0
#define configUSE_STATS_FORMATTING_FUNCTIONS 0

/* ---------- 时钟与节拍 ---------- */
#define configCPU_CLOCK_HZ                  (72000000UL)
#define configTICK_RATE_HZ                  (100UL)   /* 100Hz -> 10ms 每 tick */
#define configMAX_PRIORITIES                (5)
#define configMINIMAL_STACK_SIZE            ((uint16_t)128)
#define configMAX_TASK_NAME_LEN             (16)
#define configTOTAL_HEAP_SIZE               ((size_t)(16 * 1024))
#define configTIMER_TASK_STACK_DEPTH        (configMINIMAL_STACK_SIZE)
#define configTIMER_QUEUE_LENGTH            (10)
#define configTIMER_TASK_PRIORITY           (2)

/* ---------- Cortex-M3 中断优先级 ---------- */
/* STM32F103 只有 4 位优先级（16 级） */
#define configPRIO_BITS                     4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   5

#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* ---------- 上下文切换 ---------- */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0

/* ---------- 堆栈溢出检查：0 关闭，1/2 开启 ---------- */
#define configCHECK_FOR_STACK_OVERFLOW      0

/* ---------- 钩子与回调 ---------- */
#define configUSE_MALLOC_FAILED_HOOK        0

/* ---------- 是否包含 API ---------- */
#define INCLUDE_vTaskPrioritySet            0
#define INCLUDE_uxTaskPriorityGet           0
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_xTaskDelayUntil             1
#define INCLUDE_xTaskGetIdleTaskHandle      0
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      0
#define INCLUDE_xTaskGetCurrentTaskHandle   0
#define INCLUDE_uxTaskGetStackHighWaterMark 0
#define INCLUDE_xTaskGetTickCount           1
#define INCLUDE_eTaskGetState               0
#define INCLUDE_xTaskAbortDelay             0
#define INCLUDE_xTaskGetHandle              0
#define INCLUDE_vTaskResume                 1

/* ---------- 断言 ---------- */
#define configASSERT(x)     if ((x) == 0) { taskDISABLE_INTERRUPTS(); for (;;); }

#endif /* FREERTOS_CONFIG_H */
