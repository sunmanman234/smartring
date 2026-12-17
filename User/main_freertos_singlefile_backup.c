/*
 * main.c —— FreeRTOS 五个同级任务 · 每项工作 10ms 后轮到下一项，如此循环
 * ============================================================================
 * 平台：野火 F103 指南者，STM32F103ZE，Cortex-M3，72MHz
 * 内核：FreeRTOS v9.0.0
 *
 * 调度设计（标准写法）：
 *   - 五个任务同一优先级 tskIDLE_PRIORITY+3
 *   - 每个任务是一个标准无限循环：做自己那一小份工作 → vTaskDelay(10ms)
 *   - vTaskDelay 让任务主动阻塞 10ms，CPU 自然交给下一个同级任务
 *   - 于是五任务按 LED→蜂鸣器→按键→串口→DHT11→… 每 10ms 轮流一次
 *   - configUSE_TIME_SLICING=1 作为同级任务时间片的兜底保障
 *
 *   相比上一版修正的三点（上一版被指出“不太对”的地方）：
 *     1) 上一版任务在 for(;;) 里空转刷计数、不主动让出 —— 本版每个任务
 *        结尾都 vTaskDelay(10ms)，这是 FreeRTOS 任务的规范写法；
 *     2) 上一版 DHT11 用 taskENTER_CRITICAL() 关中断 20ms+，破坏实时性 ——
 *        本版改用 vTaskSuspendAll()（只挂起调度、不关中断），时序照样稳；
 *     3) 每个任务“做 10ms → 让出”的语义在本版一目了然。
 *
 * 五个任务：
 *   1) LED    —— RGB 七色灯，亮 500ms / 灭 500ms 交替，每轮换色
 *   2) BEEP   —— PA8/TIM1_CH1 输出 2kHz PWM，按命令开/关
 *   3) KEY    —— K1(PA0) 开关灯、K2(PC13) 开关蜂鸣器（EXTI 中断置标志）
 *   4) UART   —— 115200 命令解析 + 每秒打印五任务轮转计数
 *   5) DHT11  —— 每 2s 读一次温湿度（PE6/PE4 自动识别）
 *
 * 验证：串口每秒打印
 *   [RR-10ms] LED=.. BEEP=.. KEY=.. UART=.. DHT11=..
 * 五个数基本相等（约 100/秒），说明五个同级任务被公平地每 10ms 轮转。
 *
 * 引脚（与原工程一致）：
 *   RGB:PB5(R)/PB0(G)/PB1(B)=TIM3_CH2/3/4 部分重映射，共阳极低有效
 *   蜂鸣器:PA8=TIM1_CH1；按键:K1=PA0/EXTI0，K2=PC13/EXTI13（上升沿）
 *   串口:USART1 TX=PA9/RX=PA10；DHT11:OUT 在 PE6 或 PE4，DWT 微秒计时
 *
 * 注意：Cortex-M3 无硬件除法，本文件不使用 / 与 % 运算符。
 */

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>
#include <stddef.h>

/* ---------------- 寄存器类型定义（寄存器级，沿用原工程） ---------------- */
typedef struct { volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR; } RCC_TypeDef;
typedef struct { volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR; } GPIO_TypeDef;
typedef struct { volatile uint32_t EVCR, MAPR, EXTICR1, EXTICR2, EXTICR3, EXTICR4; } AFIO_TypeDef;
typedef struct { volatile uint32_t IMR, EMR, RTSR, FTSR, SWIER, PR; } EXTI_TypeDef;
typedef struct { volatile uint32_t ACR, KEY0, KEY1, SR; } FLASH_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR; } TIM_TypeDef;
typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_TypeDef;

#define RCC_BASE   0x40021000UL
#define AFIO_BASE  0x40010000UL
#define EXTI_BASE  0x40010400UL
#define GPIOA_BASE 0x40010800UL
#define GPIOB_BASE 0x40010C00UL
#define GPIOC_BASE 0x40011000UL
#define GPIOE_BASE 0x40011800UL
#define FLASH_BASE 0x40022000UL
#define TIM3_BASE  0x40000400UL
#define TIM1_BASE  0x40012C00UL
#define USART1_BASE 0x40013800UL

#define RCC     ((RCC_TypeDef  *)RCC_BASE)
#define AFIO    ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI    ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA   ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB   ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC   ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOE   ((GPIO_TypeDef *)GPIOE_BASE)
#define FLASH   ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3    ((TIM_TypeDef  *)TIM3_BASE)
#define TIM1    ((TIM_TypeDef  *)TIM1_BASE)
#define USART1  ((USART_TypeDef*)USART1_BASE)

#define NVIC_ISER0 (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1 (*((volatile uint32_t *)0xE000E104UL))
#define NVIC_ICER0 (*((volatile uint32_t *)0xE000E180UL))
#define NVIC_ICER1 (*((volatile uint32_t *)0xE000E184UL))

/* DWT 周期计数器（72MHz，1us=72 周期），DHT11 计时用 */
#define DEMCR      (*((volatile uint32_t *)0xE000EDFCUL))
#define DWT_CTRL   (*((volatile uint32_t *)0xE0001000UL))
#define DWT_CYCCNT (*((volatile uint32_t *)0xE0001004UL))

#define AFIO_EN (1UL<<0)
#define GPIOA_EN (1UL<<2)
#define GPIOB_EN (1UL<<3)
#define GPIOC_EN (1UL<<4)
#define GPIOE_EN (1UL<<6)
#define TIM1_EN (1UL<<11)
#define USART1_EN (1UL<<14)
#define TIM3_EN (1UL<<1)
#define TIM3_PARTIAL_REMAP (2UL<<10)
#define HSE_START (1UL<<16)
#define HSE_READY (1UL<<17)
#define PLL_START (1UL<<24)
#define PLL_READY (1UL<<25)
#define PLLSRC_HSE (1UL<<16)
#define PLLMUL_X9 (7UL<<18)
#define PLL_AS_SYSCLK (2UL<<0)
#define PLL_SYSCLK_RDY (2UL<<2)
#define APB1_DIV2 (4UL<<8)
#define FLASH_LATENCY_2 (2UL<<0)
#define FLASH_PRFTBE (1UL<<4)

#define KEY1_PIN (1UL<<0)      /* PA0  / K1 */
#define KEY2_PIN (1UL<<13)     /* PC13 / K2 */
#define EXTI0_LINE (1UL<<0)
#define EXTI13_LINE (1UL<<13)
#define EXTI_SRC_PA 0x0UL
#define EXTI_SRC_PC 0x2UL
#define EXTI0_IRQn 6UL
#define USART1_IRQn 37UL
#define EXTI15_10_IRQn 40UL

#define USART_BRR_115200 0x271UL
#define USART_SR_RXNE (1UL<<5)
#define USART_SR_TXE (1UL<<7)
#define USART_CR1_UE (1UL<<13)
#define USART_CR1_TE (1UL<<3)
#define USART_CR1_RE (1UL<<2)
#define USART_CR1_RXNEIE (1UL<<5)
#define USART_CR1_TXEIE (1UL<<7)

#define TX_BUF_SIZE 512UL
#define CMD_BUF_SIZE 32UL
#define PWM_PERIOD 256UL
#define BEEP_TIM_ARR 35999UL
#define BEEP_TIM_CCR 18000UL
#define RAINBOW_COLORS 7UL

/* DHT11 时序常量（DWT 周期） */
#define DHT_20MS 1440000UL
#define DHT_200US 14400UL
#define DHT_ONE_MIN 3600UL
#define DHT_RES_LOW_MIN 3600UL
#define DHT_RES_LOW_MAX 9360UL
#define DHT_RES_HIGH_MIN 3600UL
#define DHT_RES_HIGH_MAX 9360UL

/* 调度节拍换算：configTICK_RATE_HZ=100 -> 1 tick=10ms */
#define TASK_SLICE_MS  10UL
#define LED_HALF_MS    500UL
#define LED_STEP_TICKS (LED_HALF_MS / TASK_SLICE_MS)   /* 50 次 = 500ms */
#define STAT_TICKS     (1000UL / TASK_SLICE_MS)        /* 100 次 = 1s */
#define DHT_TICKS      (2000UL / TASK_SLICE_MS)        /* 200 次 = 2s */
#define TASK_PRIO      (tskIDLE_PRIORITY + 3)

static const uint8_t rainbow[RAINBOW_COLORS][3] =
{
    {255u,  0u,  0u}, {255u,128u,  0u}, {255u,255u,  0u}, {  0u,255u,  0u},
    {  0u,255u,255u}, {  0u,  0u,255u}, {128u,  0u,255u}
};

/* ---------------- 任务/中断共享的全局状态 ---------------- */
static volatile uint8_t  g_led_run;       /* 1=彩虹闪烁 */
static volatile uint8_t  g_beep_on;
static volatile uint8_t  g_req_k1, g_req_k2;
static volatile uint8_t  g_tx_buf[TX_BUF_SIZE];
static volatile uint32_t g_tx_head, g_tx_tail;
static volatile uint8_t  g_cmd_buf[CMD_BUF_SIZE];
static volatile uint32_t g_cmd_head, g_cmd_tail;
static uint32_t g_dht_sel, g_dht_shown_sel, g_dht_mask, g_dht_shift;
static volatile uint32_t g_runCnt[5];     /* 各任务获得运行的次数 */

static void set_rgb(uint8_t r, uint8_t g, uint8_t b);
static void beep_set(uint8_t on);
static void uart_puts(const char *s);
static void uart_put_u32(uint32_t v);

/* ================= 外设中断（只置标志/环形缓冲，不调用 FreeRTOS API） ================= */
void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI0_LINE;
    EXTI->IMR &= ~EXTI0_LINE;
    g_req_k1 = 1u;
}
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & EXTI13_LINE) != 0UL)
    {
        EXTI->PR = EXTI13_LINE;
        EXTI->IMR &= ~EXTI13_LINE;
        g_req_k2 = 1u;
    }
}
static void tx_push(uint8_t c)
{
    uint32_t next = g_tx_head + 1UL;
    if (next >= TX_BUF_SIZE) next = 0UL;
    if (next != g_tx_tail)
    {
        g_tx_buf[g_tx_head] = c;
        g_tx_head = next;
        USART1->CR1 |= USART_CR1_TXEIE;
    }
}
static void cmd_push(uint8_t c)
{
    uint32_t next = g_cmd_head + 1UL;
    if (next >= CMD_BUF_SIZE) next = 0UL;
    if (next != g_cmd_tail) { g_cmd_buf[g_cmd_head] = c; g_cmd_head = next; }
}
static void uart_irq_disable(void) { NVIC_ICER1 = (1UL << (USART1_IRQn - 32UL)); }
static void uart_irq_enable(void)  { NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL)); }
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if ((sr & USART_SR_RXNE) != 0UL)
    {
        uint8_t c = (uint8_t)USART1->DR;
        tx_push(c);      /* 回显 */
        cmd_push(c);     /* 命令入队 */
    }
    if ((sr & USART_SR_TXE) != 0UL)
    {
        if (g_tx_tail != g_tx_head)
        {
            USART1->DR = (uint32_t)g_tx_buf[g_tx_tail];
            g_tx_tail++;
            if (g_tx_tail >= TX_BUF_SIZE) g_tx_tail = 0UL;
        }
        else USART1->CR1 &= ~USART_CR1_TXEIE;
    }
}

/* ================= 底层输出 ================= */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint32_t)r;   /* PB5 */
    TIM3->CCR3 = (uint32_t)g;   /* PB0 */
    TIM3->CCR4 = (uint32_t)b;   /* PB1 */
}
static void beep_set(uint8_t on)
{
    TIM1->CCR1 = (on != 0u) ? BEEP_TIM_CCR : 0UL;
    g_beep_on = on;
    TIM1->EGR = 1UL;
}
static void uart_puts(const char *s)
{
    uart_irq_disable();
    while (*s != '\0') { tx_push((uint8_t)*s); s++; }
    uart_irq_enable();
}
/* 纯减法输出十进制，不用 / 与 % */
static void uart_put_u32(uint32_t v)
{
    static const uint32_t pow10[10] = {
        1000000000UL,100000000UL,10000000UL,1000000UL,100000UL,
        10000UL,1000UL,100UL,10UL,1UL
    };
    uint32_t started = 0UL, i;
    for (i = 0UL; i < 10UL; i++)
    {
        uint32_t d = 0UL;
        while (v >= pow10[i]) { v -= pow10[i]; d++; }
        if ((d != 0UL) || (started != 0UL) || (i == 9UL))
        {
            uart_irq_disable();
            tx_push((uint8_t)('0' + (int)d));
            uart_irq_enable();
            started = 1UL;
        }
    }
}

/* ================= DHT11 单总线驱动 ================= */
static void dwt_init(void)
{
    DEMCR |= (1UL << 24);
    DWT_CYCCNT = 0UL;
    DWT_CTRL |= 1UL;
}
static void dht_select(uint32_t idx)
{
    if (idx == 0UL) { g_dht_mask=(1UL<<6); g_dht_shift=24UL; }  /* PE6 */
    else            { g_dht_mask=(1UL<<4); g_dht_shift=16UL; }  /* PE4 */
}
static void dht_bus_release(void)
{
    GPIOE->BSRR = g_dht_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << g_dht_shift);
    GPIOE->CRL |=  ((uint32_t)0x8UL << g_dht_shift);
}
static void dht_bus_low(void)
{
    GPIOE->BRR = g_dht_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << g_dht_shift);
    GPIOE->CRL |=  ((uint32_t)0x3UL << g_dht_shift);
}
static void dht_delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}
static int dht_wait_level(uint32_t level, uint32_t timeout)
{
    uint32_t start = DWT_CYCCNT;
    while (((GPIOE->IDR & g_dht_mask) != 0UL) != (level != 0UL))
    {
        if ((uint32_t)(DWT_CYCCNT - start) >= timeout) return 0;
    }
    return 1;
}
static int dht_measure_level(uint32_t level, uint32_t timeout, uint32_t *elapsed)
{
    uint32_t start;
    if (dht_wait_level(level, timeout) == 0) return 0;
    start = DWT_CYCCNT;
    while (((GPIOE->IDR & g_dht_mask) != 0UL) == (level != 0UL))
    {
        if ((uint32_t)(DWT_CYCCNT - start) >= timeout) return 0;
    }
    *elapsed = (uint32_t)(DWT_CYCCNT - start);
    return 1;
}
static int dht11_read(uint8_t *buf)
{
    uint32_t i, dur;
    uint8_t byte = 0u, idx = 0u;
    uint32_t sum;
    dht_bus_low(); dht_delay_cycles(DHT_20MS); dht_bus_release();
    if (dht_measure_level(0UL, DHT_200US, &dur) == 0) return 0;
    if ((dur < DHT_RES_LOW_MIN) || (dur > DHT_RES_LOW_MAX)) return 0;
    if (dht_measure_level(1UL, DHT_200US, &dur) == 0) return 0;
    if ((dur < DHT_RES_HIGH_MIN) || (dur > DHT_RES_HIGH_MAX)) return 0;
    for (i = 0UL; i < 40UL; i++)
    {
        if (dht_measure_level(0UL, DHT_200US, &dur) == 0) return 0;
        if (dht_measure_level(1UL, DHT_200US, &dur) == 0) return 0;
        byte <<= 1;
        if (dur > DHT_ONE_MIN) byte |= 1u;
        if ((i & 7UL) == 7UL) { buf[idx] = byte; idx++; byte = 0u; }
    }
    sum = ((uint32_t)buf[0]+buf[1]+buf[2]+buf[3]) & 0xFFUL;
    return (sum == (uint32_t)buf[4]) ? 1 : 0;
}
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
static void dht_task_once(void)
{
    uint8_t d[5];
    uint32_t first = g_dht_sel, second = (g_dht_sel==0UL)?1UL:0UL, ok = 0UL;
    dht_select(first);
    if (dht11_read(d) != 0) ok = 1UL;
    else
    {
        dht_select(second);
        if (dht11_read(d) != 0) { g_dht_sel = second; ok = 1UL; }
        else dht_select(first);
    }
    if (ok == 0UL) { uart_puts("[DHT11] ERROR: no data on PE6/PE4\r\n"); return; }
    if (g_dht_sel != g_dht_shown_sel)
    {
        uart_puts(g_dht_sel==0UL ? "[DHT11] OUT=PE6(JP4 IO2)\r\n" : "[DHT11] OUT=PE4(E4)\r\n");
        g_dht_shown_sel = g_dht_sel;
    }
    dht_print_value(d);
}

/* ================= 硬件初始化 ================= */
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
static void gpio_init(void)
{
    RCC->APB2ENR |= AFIO_EN|GPIOA_EN|GPIOB_EN|GPIOC_EN|GPIOE_EN;
    GPIOA->CRL &= ~((uint32_t)0xFUL); GPIOA->CRL |= (1UL<<2);      /* PA0 输入 */
    GPIOA->CRH &= ~((uint32_t)0xFUL); GPIOA->CRH |= 0xBUL;         /* PA8 复用 */
    GPIOC->CRH &= ~((uint32_t)0xFUL<<20); GPIOC->CRH |= ((uint32_t)0x4UL<<20);
    GPIOB->BSRR = (1UL<<5)|(1UL<<0)|(1UL<<1);
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0x2UL<<0)|((uint32_t)0x2UL<<4)|((uint32_t)0x2UL<<20));
}
static void tim1_beep_init(void)
{
    RCC->APB2ENR |= TIM1_EN;
    TIM1->CR1=0UL; TIM1->PSC=0UL; TIM1->ARR=BEEP_TIM_ARR; TIM1->CCR1=0UL;
    TIM1->CCMR1 = ((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM1->CCER = 1UL; TIM1->BDTR = (1UL<<15); TIM1->EGR = 1UL;
    TIM1->CR1 = ((uint32_t)1UL<<7)|1UL;
}
static void tim3_pwm_init(void)
{
    RCC->APB2ENR |= AFIO_EN; RCC->APB1ENR |= TIM3_EN;
    AFIO->MAPR &= ~((uint32_t)(0x3UL<<10)); AFIO->MAPR |= TIM3_PARTIAL_REMAP;
    TIM3->PSC=0UL; TIM3->ARR=PWM_PERIOD-1UL;
    TIM3->CCR2=0UL; TIM3->CCR3=0UL; TIM3->CCR4=0UL;
    TIM3->CCMR1 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11);
    TIM3->CCMR2 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11)|((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM3->CCER = ((uint32_t)1UL<<4)|((uint32_t)1UL<<5)|((uint32_t)1UL<<8)|
                 ((uint32_t)1UL<<9)|((uint32_t)1UL<<12)|((uint32_t)1UL<<13);
    TIM3->EGR = 1UL; TIM3->CR1 = ((uint32_t)1UL<<7)|1UL;
}
static void rgb_gpio_to_af(void)
{
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0xBUL<<0)|((uint32_t)0xBUL<<4)|((uint32_t)0xBUL<<20));
}
static void exti_key_init(void)
{
    RCC->APB2ENR |= AFIO_EN;
    AFIO->EXTICR1 &= ~((uint32_t)0xFUL); AFIO->EXTICR1 |= (EXTI_SRC_PA<<0);
    AFIO->EXTICR4 &= ~((uint32_t)0xFUL<<4); AFIO->EXTICR4 |= (EXTI_SRC_PC<<4);
    EXTI->RTSR |= EXTI0_LINE|EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE|EXTI13_LINE);
    EXTI->IMR  |= EXTI0_LINE|EXTI13_LINE;
    EXTI->PR    = EXTI0_LINE|EXTI13_LINE;
    NVIC_ISER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL << ((EXTI15_10_IRQn-32UL) & 0x1FUL));
}
static void usart1_init(void)
{
    RCC->APB2ENR |= USART1_EN;
    GPIOA->CRH &= ~(((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<8));
    GPIOA->CRH |=  (((uint32_t)0xBUL<<4)|((uint32_t)0x4UL<<8));
    g_tx_head=0UL; g_tx_tail=0UL; g_cmd_head=0UL; g_cmd_tail=0UL;
    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    NVIC_ISER1 = (1UL << (USART1_IRQn-32UL));
}

/* ================= 五个同级任务：做事 → 主动延时 10ms → 下一个 ================= */

/* 任务1 LED：本任务全权管理闪烁状态机；开灯立即亮红，之后亮500ms/灭500ms换色 */
static void vLEDTask(void *pv)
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
            set_rgb(rainbow[0][0], rainbow[0][1], rainbow[0][2]);
        }
        else if (g_led_run == 0u)                       /* 关闭：熄灭并复位 */
        {
            step = 0UL; lit = 0u;
            set_rgb(0u, 0u, 0u);
        }
        else if (lit != 0u)                             /* 亮相位到时 -> 熄灭 */
        {
            step++;
            if (step >= (uint32_t)LED_STEP_TICKS)
            {
                step = 0UL; lit = 0u;
                set_rgb(0u, 0u, 0u);
            }
        }
        else                                            /* 灭相位到时 -> 换下一色点亮 */
        {
            step++;
            if (step >= (uint32_t)LED_STEP_TICKS)
            {
                step = 0UL; lit = 1u;
                color_idx++;
                if (color_idx >= RAINBOW_COLORS) color_idx = 0UL;
                set_rgb(rainbow[color_idx][0], rainbow[color_idx][1], rainbow[color_idx][2]);
            }
        }
        prev_run = g_led_run;
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));       /* 让出 CPU 10ms */
    }
}

/* 任务2 蜂鸣器：把 g_beep_on 的状态应用到 PWM */
static void vBeepTask(void *pv)
{
    uint8_t applied = 0xFFu;
    (void)pv;
    for (;;)
    {
        g_runCnt[1]++;
        if (g_beep_on != applied) { applied = g_beep_on; beep_set(applied); }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
}

/* 任务3 按键：读取 EXTI 置位的请求，K1 开关灯、K2 开关蜂鸣器 */
static void vKeyTask(void *pv)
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

/* 任务4 串口：解析命令 + 每秒打印一次轮转计数 */
static void vUartTask(void *pv)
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

/* 任务5 DHT11：每 2s 读一次；用 vTaskSuspendAll 挂起调度（不关中断）保护时序 */
static void vDHT11Task(void *pv)
{
    uint32_t tick = 0UL;
    (void)pv;
    for (;;)
    {
        g_runCnt[4]++;
        tick++;
        if (tick >= (uint32_t)DHT_TICKS)
        {
            tick = 0UL;
            vTaskSuspendAll();           /* 只挂起任务切换，中断照常响应 */
            dht_task_once();
            xTaskResumeAll();
        }
        vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS));
    }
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
    /* 1) 硬件初始化 */
    gpio_init();
    tim3_pwm_init();
    tim1_beep_init();
    rgb_gpio_to_af();
    exti_key_init();
    usart1_init();

    g_req_k1 = 0u; g_req_k2 = 0u;
    g_led_run = 0u;
    set_rgb(0u, 0u, 0u);
    beep_set(0u);

    dwt_init();
    g_dht_sel = 0UL; g_dht_shown_sel = 0xFFFFFFFFUL;
    dht_select(0UL); dht_bus_release();
    dht_select(1UL); dht_bus_release();
    dht_select(g_dht_sel);

    for (i = 0; i < 5; i++) g_runCnt[i] = 0UL;
    print_banner();

    /* 2) 创建五个同级任务 */
    xTaskCreate(vLEDTask,   "LED",   128, NULL, TASK_PRIO, NULL);
    xTaskCreate(vBeepTask,  "BEEP",  128, NULL, TASK_PRIO, NULL);
    xTaskCreate(vKeyTask,   "KEY",   128, NULL, TASK_PRIO, NULL);
    xTaskCreate(vUartTask,  "UART",  192, NULL, TASK_PRIO, NULL);
    xTaskCreate(vDHT11Task, "DHT11", 256, NULL, TASK_PRIO, NULL);

    /* 3) 启动调度器 */
    vTaskStartScheduler();
    for (;;) { }
}
