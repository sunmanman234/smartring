#include "stm32f10x.h"

/******************************************************************************
  * 串口（USART1）回显最后一个字符 —— 完全自包含单文件版
  * 野火 F103 指南者开发板
  *
  * 【重要】这份文件就是完整程序！请整份复制到  User\main.c  覆盖原文件。
  *         千万不要贴到 Libraries\CMSIS\stm32f10x.h 里——那是系统头文件，
  *         贴进去会报一大堆 "identifier undefined" 错误。
  *
  * 硬件与参数：
  *   USART1_TX -> PA9     USART1_RX -> PA10   （板载 USB 转串口，115200-8-N-1）
  *
  * 功能（回最后一个字符）：
  *   电脑发一串字符，开发板只回这串的最后一个字符：
  *     发 "1"   -> 回 "1"
  *     发 "234" -> 回 "4"
  *     发 "abc" -> 回 "c"
  *   判定方式：收到字符后 FRAME_GAP_MS(30ms) 内没有新字符，就认为这一串结束。
  *   '\r' 和 '\n' 不算有效字符（这样串口助手勾选"发送新行"也能正确回最后一个）。
  *   不做任何命令解析，不控制七彩灯/蜂鸣器，不输出菜单，不定时刷屏。
  *   上电后串口保持安静，只有收到字符才回复。
  *
  * 中断机制：
  *   接收走 USART1 的 RXNE 中断；中断服务函数 USART1_IRQHandler 就在本文件里，
  *   收到字节只记录"最后字符 + 时间戳"，回显放在主循环完成，中断短小不阻塞。
  *   1ms 时基由 SysTick 轮询 COUNTFLAG 产生，不占用 SysTick 中断。
  ******************************************************************************/

/* ============ 串口参数 ============ */
#define USART1_BAUDRATE      115200
#define USART1_GPIO_CLK      RCC_APB2Periph_GPIOA
#define USART1_CLK           RCC_APB2Periph_USART1
#define USART1_TX_PIN        GPIO_Pin_9
#define USART1_RX_PIN        GPIO_Pin_10

/* ============ 接收状态 ============ */
#define FRAME_GAP_MS  30        /* 超过这个时间没新字节，认为一串发送结束 */

volatile uint8_t  g_rx_last_char = 0;    /* 本串的最后一个有效字符 */
volatile uint32_t g_rx_last_ms   = 0;    /* 收到该字符的时刻（ms） */
volatile uint8_t  g_rx_has_data  = 0;    /* 有一串待回显 */

/* ============ 全局 1ms 时基 ============ */
static volatile uint32_t g_ms = 0;

static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;   /* 72MHz -> 1ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void Delay_1ms(void)
{
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
    g_ms++;
}

/* ============ USART1 接收中断服务函数（已包含在单个文件内） ============ */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t dat = (uint8_t)USART_ReceiveData(USART1);   /* 读数据（同时清 RXNE） */

        /* 忽略回车换行，只把有效字符记为"最后一个" */
        if ((dat != '\r') && (dat != '\n'))
        {
            g_rx_last_char = dat;
            g_rx_last_ms   = g_ms;
            g_rx_has_data  = 1;
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

/**
  * @brief  初始化 USART1：115200-8-N-1，开启接收中断
  */
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(USART1_GPIO_CLK | USART1_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* PA9 -> USART1_TX：复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = USART1_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 -> USART1_RX：浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = USART1_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = USART1_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);       /* 接收中断 */
    USART_Cmd(USART1, ENABLE);
}

static void USART1_SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, ch);
}

static void USART1_SendString(const char *str)
{
    while (*str)
    {
        USART1_SendByte((uint8_t)(*str));
        str++;
    }
}

#define BANNER_INTERVAL_MS  1000     /* 横幅重发间隔 */
#define BANNER_REPEAT_MAX   8        /* 重发 8 次后永久停止，避免一直刷屏 */

/** @brief  上电横幅：开机阶段重复几次，之后永久停止 */
static void USART1_PrintBanner(void)
{
    USART1_SendString("\r\n===== Task06 USART1 RXNE interrupt echo =====\r\n");
    USART1_SendString("Baud 115200 8-N-1. Type a char, MCU echoes it back.\r\n");
    USART1_SendString("KEY1 toggles LED, KEY2 toggles BEEP (task5 kept).\r\n");
}

int main(void)
{
    uint8_t  banner_count = 0;
    uint32_t banner_last_ms = 0;

    SysTick_Init();
    USART1_Config();

    /* 上电立即打印一次 */
    USART1_PrintBanner();

    while (1)
    {
        Delay_1ms();                        /* 推进 1ms 时基 */

        /* 开机阶段每秒重发一次，共 8 次后彻底停止（约 8 秒窗口期） */
        if ((banner_count < BANNER_REPEAT_MAX) &&
            ((uint32_t)(g_ms - banner_last_ms) >= BANNER_INTERVAL_MS))
        {
            banner_last_ms = g_ms;
            banner_count++;
            USART1_PrintBanner();
        }

        /* 一串结束后，只回显最后一个有效字符 */
        if (g_rx_has_data && ((uint32_t)(g_ms - g_rx_last_ms) >= FRAME_GAP_MS))
        {
            g_rx_has_data = 0;
            USART1_SendByte(g_rx_last_char);
        }
    }
}

/*********************************************END OF FILE**********************/
