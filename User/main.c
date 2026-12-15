#include "stm32f10x.h"

/******************************************************************************
  * SysTick 精准 500ms 闪灯 + 串口命令控制
  * 野火 F103 指南者开发板 / STM32F103ZE
  *
  * 【功能一】SysTick 精准定时闪灯
  *   上电默认：板载 RGB 灯 亮 500ms -> 灭 500ms -> 亮 500ms ... 交替循环。
  *   时基由 SysTick 产生：72MHz / 72000 = 1ms，累计 500 次即精准 500ms。
  *
  * 【功能二】野火调试助手（USART1，115200-8-N-1）发送字符命令
  *   发送 1  -> 灯常亮（停止闪烁，保持点亮）
  *   发送 2  -> 灯熄灭（停止闪烁，保持熄灭）
  *   发送 3  -> 蜂鸣器响
  *   发送 4  -> 蜂鸣器停
  *   发送 0  -> 全部关闭（灯灭 + 蜂鸣器停）
  *   发送 5  -> 恢复 500ms 自动闪烁（附加功能，方便再次观察闪烁）
  *   发送 ?  -> 打印命令菜单
  *   收到命令后下位机会回显执行结果，方便在调试助手里确认。
  *
  * 【硬件连接】
  *   USART1_TX -> PA9    USART1_RX -> PA10  （板载 USB 转串口）
  *   板载 RGB（共阳，低电平点亮）：R=PB5, G=PB0, B=PB1
  *   蜂鸣器 -> PA8                    （PA8=1 响，PA8=0 停）
  *
  * 【程序结构】
  *   整个程序自包含于 main.c，串口接收中断服务函数 USART1_IRQHandler
  *   也写在同一个文件里，工程无需 stm32f10x_it.c 参与编译。
  ******************************************************************************/

/* ==================== 串口参数 ==================== */
#define USART1_BAUDRATE      115200
#define USART1_GPIO_CLK      RCC_APB2Periph_GPIOA
#define USART1_CLK           RCC_APB2Periph_USART1
#define USART1_TX_PIN        GPIO_Pin_9
#define USART1_RX_PIN        GPIO_Pin_10

/* ==================== 板载 RGB 灯（共阳，低电平点亮）==================== */
#define LED_GPIO_PORT        GPIOB
#define LED_GPIO_CLK         RCC_APB2Periph_GPIOB
#define LED_R_PIN            GPIO_Pin_5
#define LED_G_PIN            GPIO_Pin_0
#define LED_B_PIN            GPIO_Pin_1
#define LED_ALL_PIN          (LED_R_PIN | LED_G_PIN | LED_B_PIN)

/* 共阳接法：拉低点亮，拉高熄灭。这里点亮为白色（R+G+B 全亮） */
#define LED_ON()             GPIO_ResetBits(LED_GPIO_PORT, LED_ALL_PIN)
#define LED_OFF()            GPIO_SetBits(LED_GPIO_PORT, LED_ALL_PIN)

/* ==================== 蜂鸣器（PA8，高电平响）==================== */
#define BEEP_GPIO_PORT       GPIOA
#define BEEP_GPIO_CLK        RCC_APB2Periph_GPIOA
#define BEEP_PIN             GPIO_Pin_8
#define BEEP_ON()            GPIO_SetBits(BEEP_GPIO_PORT, BEEP_PIN)
#define BEEP_OFF()           GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_PIN)

/* ==================== 灯的工作模式 ==================== */
typedef enum
{
    LED_MODE_BLINK = 0,     /* 500ms 亮灭自动交替（上电默认） */
    LED_MODE_ON,            /* 强制常亮（命令 1） */
    LED_MODE_OFF            /* 强制熄灭（命令 2 / 0） */
} LedMode_TypeDef;

#define BLINK_HALF_PERIOD_MS   500     /* 亮 500ms、灭 500ms */

/* ==================== 全局状态 ==================== */
static volatile uint32_t g_ms = 0;             /* SysTick 产生的 1ms 时基计数 */
static volatile uint8_t  g_rx_byte = 0;        /* 串口收到的字节 */
static volatile uint8_t  g_rx_flag = 0;        /* 收到新字节标志 */

static LedMode_TypeDef   g_led_mode   = LED_MODE_BLINK;
static uint8_t           g_led_on     = 0;     /* 当前灯的物理状态：1 亮 / 0 灭 */
static uint32_t          g_blink_ms   = 0;     /* 上次翻转的时刻 */

/* ==================== SysTick：精准 1ms 时基（轮询 COUNTFLAG，不占中断）==================== */
static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;             /* 先关闭 */
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;          /* 72MHz -> 1ms 中断一次 */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/** @brief  阻塞等待 1ms 到来并推进时基 */
static void Delay_1ms(void)
{
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
    g_ms++;
}

/* ==================== GPIO 初始化 ==================== */
static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_ALL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;      /* 推挽输出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);

    LED_OFF();                                             /* 上电先熄灭 */
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF();                                            /* 上电蜂鸣器不响 */
}

/* ==================== USART1 收发 ==================== */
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

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);        /* 开启接收中断 */
    USART_Cmd(USART1, ENABLE);
}

/** @brief  USART1 接收中断：只记录字节并置标志，命令解析放到主循环 */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t dat = (uint8_t)USART_ReceiveData(USART1);  /* 读数据同时清 RXNE */

        /* 忽略回车换行，调试助手勾选"发送新行"也能正确识别命令 */
        if ((dat != '\r') && (dat != '\n'))
        {
            g_rx_byte = dat;
            g_rx_flag = 1;
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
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

static void PrintMenu(void)
{
    USART1_SendString("\r\n=== SysTick 500ms LED + USART1 command ===\r\n");
    USART1_SendString("Baud 115200 8-N-1. Commands:\r\n");
    USART1_SendString("1: LED ON   2: LED OFF\r\n");
    USART1_SendString("3: BEEP ON  4: BEEP OFF\r\n");
    USART1_SendString("0: ALL OFF  5: LED 500ms blink  ?: menu\r\n");
}

/* ==================== 灯状态统一切换 ==================== */
static void LED_WriteState(uint8_t on)
{
    g_led_on = on;
    if (on)
    {
        LED_ON();
    }
    else
    {
        LED_OFF();
    }
}

int main(void)
{
    uint8_t cmd;

    SysTick_Init();
    USART1_Config();
    LED_GPIO_Config();
    BEEP_GPIO_Config();

    /* 上电默认进入 500ms 自动闪烁，从"灭"开始 */
    g_led_mode = LED_MODE_BLINK;
    g_blink_ms = g_ms;
    LED_WriteState(0);
    BEEP_OFF();

    PrintMenu();

    while (1)
    {
        Delay_1ms();                                       /* 推进 1ms 精准时基 */

        /* ---- 自动模式：SysTick 精准 500ms 亮灭交替 ---- */
        if ((g_led_mode == LED_MODE_BLINK) &&
            ((uint32_t)(g_ms - g_blink_ms) >= BLINK_HALF_PERIOD_MS))
        {
            g_blink_ms = g_ms;
            LED_WriteState(!g_led_on);
        }

        /* ---- 解析串口命令 ---- */
        if (g_rx_flag)
        {
            g_rx_flag = 0;
            cmd = g_rx_byte;

            switch (cmd)
            {
                case '1':                                  /* 灯常亮 */
                    g_led_mode = LED_MODE_ON;
                    LED_WriteState(1);
                    USART1_SendString("LED ON\r\n");
                    break;

                case '2':                                  /* 灯熄灭 */
                    g_led_mode = LED_MODE_OFF;
                    LED_WriteState(0);
                    USART1_SendString("LED OFF\r\n");
                    break;

                case '3':                                  /* 蜂鸣器响 */
                    BEEP_ON();
                    USART1_SendString("BEEP ON\r\n");
                    break;

                case '4':                                  /* 蜂鸣器停 */
                    BEEP_OFF();
                    USART1_SendString("BEEP OFF\r\n");
                    break;

                case '0':                                  /* 全部关闭 */
                    g_led_mode = LED_MODE_OFF;
                    LED_WriteState(0);
                    BEEP_OFF();
                    USART1_SendString("ALL OFF\r\n");
                    break;

                case '5':                                  /* 恢复 500ms 自动闪烁 */
                    g_led_mode = LED_MODE_BLINK;
                    g_blink_ms = g_ms;
                    LED_WriteState(0);
                    USART1_SendString("LED 500ms BLINK\r\n");
                    break;

                case '?':
                    PrintMenu();
                    break;

                default:
                    USART1_SendString("Unknown cmd\r\n");
                    break;
            }
        }
    }
}

/*********************************************END OF FILE**********************/
