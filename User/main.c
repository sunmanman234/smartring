/*
 * main.c —— FreeRTOS 五个同级任务 · 每项工作 10ms 后轮到下一项，如此循环
 * ============================================================================
 * 平台：野火 F103 指南者，STM32F103ZE，Cortex-M3，72MHz
 * 内核：FreeRTOS v9.0.0
 *
 * 工程结构（野火风格，与 Task09_FreeRTOSMulti 一致）：
 *   USER:  main.c + bsp_*.c(外设驱动) + *_task.c(五个任务) + app_config.c(全局)
 *   FreeRTOS/src : tasks.c queue.c list.c heap_4.c
 *   FreeRTOS/port: port.c (FreeRTOSConfig.h)
 *
 * 调度设计：
 *   - 五个任务同一优先级 tskIDLE_PRIORITY+3
 *   - 每个任务：做事 -> vTaskDelay(10ms) 主动让出 -> 下一个同级任务
 *   - tick=10ms，configUSE_TIME_SLICING=1 兜底，构成公平轮转
 *   - 串口每秒打印 [RR-10ms] 各任务运行次数（应基本相等）验证轮转
 *
 * 命令：1 LED开  2 LED关  3 蜂鸣器开  4 蜂鸣器关  0 全关
 * 引脚：RGB PB5/PB0/PB1(TIM3_CH2/3/4)，蜂鸣器 PA8(TIM1_CH1)，
 *       按键 K1=PA0/EXTI0 K2=PC13/EXTI13，串口 PA9/PA10，DHT11 PE6/PE4
 */
#include "bsp_reg.h"
#include "app_config.h"
#include "bsp_led.h"
#include "bsp_beep.h"
#include "bsp_exti.h"
#include "bsp_usart.h"
#include "bsp_dht11.h"

/* 系统时钟初始化：HSE 9 倍频到 72MHz（启动文件调用） */
void SystemInit(void)
{
    uint32_t timeout;
    FLASH->ACR = (FLASH->ACR & ~((uint32_t)0x7UL)) | FLASH_LATENCY_2 | FLASH_PRFTBE;
    RCC->CR |= HSE_START;
    timeout = 0UL;
    while ((RCC->CR & HSE_READY) == 0UL) { timeout++; if (timeout > 2000000UL) break; }
    RCC->CFGR &= ~((uint32_t)(0xFUL<<18));
    RCC->CFGR |= PLLSRC_HSE | PLLMUL_X9;
    RCC->CFGR &= ~((uint32_t)(0x7UL<<8));
    RCC->CFGR |= APB1_DIV2;
    RCC->CR |= PLL_START;
    timeout = 0UL;
    while ((RCC->CR & PLL_READY) == 0UL) { timeout++; if (timeout > 2000000UL) break; }
    RCC->CFGR &= ~((uint32_t)0x3UL);
    RCC->CFGR |= PLL_AS_SYSCLK;
    while ((RCC->CFGR & ((uint32_t)0xCUL)) != PLL_SYSCLK_RDY) { }
}

static void print_banner(void)
{
    uart_puts("\r\n================================================\r\n");
    uart_puts(" FreeRTOS: 5 SAME-PRIORITY TASKS / 10ms ROUND-ROBIN\r\n");
    uart_puts("   1)LED  2)BEEP  3)KEY  4)UART  5)DHT11\r\n");
    uart_puts(" Each task: work -> vTaskDelay(10ms) -> next task\r\n");
    uart_puts(" Cmd: 1 LED ON  2 LED OFF  3 BEEP ON  4 BEEP OFF  0 ALL OFF\r\n");
    uart_puts(" Every 1s prints each task's run count (~equal)\r\n");
    uart_puts("================================================\r\n\r\n");
}

int main(void)
{
    int i;

    /* 1) 硬件初始化（各外设驱动分散在 bsp_*.c） */
    LED_GPIO_Init();
    BEEP_Init();
    EXTI_Key_Init();
    USART1_Init();
    DHT11_Init();

    g_led_run = 0u;
    g_beep_on = 0u;
    LED_SetRGB(0u, 0u, 0u);
    BEEP_Set(0u);

    for (i = 0; i < 5; i++) g_runCnt[i] = 0UL;
    print_banner();

    /* 2) 创建五个同级任务 */
    xTaskCreate(vLEDTask,   "LED",   STK_LED,   NULL, TASK_PRIO, NULL);
    xTaskCreate(vBeepTask,  "BEEP",  STK_BEEP,  NULL, TASK_PRIO, NULL);
    xTaskCreate(vKeyTask,   "KEY",   STK_KEY,   NULL, TASK_PRIO, NULL);
    xTaskCreate(vUartTask,  "UART",  STK_UART,  NULL, TASK_PRIO, NULL);
    xTaskCreate(vDHT11Task, "DHT11", STK_DHT11, NULL, TASK_PRIO, NULL);

    /* 3) 启动调度器 */
    vTaskStartScheduler();
    for (;;) { }
}
