/*
 * bsp_usart.c —— USART1 串口驱动与中断服务函数
 */
#include "bsp_reg.h"
#include "bsp_usart.h"

static volatile uint8_t  s_tx_buf[TX_BUF_SIZE];
static volatile uint32_t s_tx_head, s_tx_tail;

volatile uint8_t  g_cmd_buf[CMD_BUF_SIZE];
volatile uint32_t g_cmd_head, g_cmd_tail;

static void tx_push(uint8_t c)
{
    uint32_t next = s_tx_head + 1UL;
    if (next >= TX_BUF_SIZE) next = 0UL;
    if (next != s_tx_tail)
    {
        s_tx_buf[s_tx_head] = c;
        s_tx_head = next;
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
        if (s_tx_tail != s_tx_head)
        {
            USART1->DR = (uint32_t)s_tx_buf[s_tx_tail];
            s_tx_tail++;
            if (s_tx_tail >= TX_BUF_SIZE) s_tx_tail = 0UL;
        }
        else USART1->CR1 &= ~USART_CR1_TXEIE;
    }
}

void USART1_Init(void)
{
    RCC->APB2ENR |= GPIOA_EN | USART1_EN;
    GPIOA->CRH &= ~(((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<8));
    GPIOA->CRH |=  (((uint32_t)0xBUL<<4)|((uint32_t)0x4UL<<8));   /* PA9 TX 复用 / PA10 RX 输入 */
    s_tx_head=0UL; s_tx_tail=0UL; g_cmd_head=0UL; g_cmd_tail=0UL;
    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    NVIC_ISER1 = (1UL << (USART1_IRQn-32UL));
}

void uart_puts(const char *s)
{
    uart_irq_disable();
    while (*s != '\0') { tx_push((uint8_t)*s); s++; }
    uart_irq_enable();
}

/* 纯减法输出十进制，不用 / 与 %（Cortex-M3 无硬件除法） */
void uart_put_u32(uint32_t v)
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
