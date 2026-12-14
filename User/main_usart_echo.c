#include "stm32f10x.h"

/******************************************************************************
  * 串口（USART1）接收中断 + 回显（Echo）（野火 F103 指南者）
  *
  * 硬件连接：
  *   USART1_TX -> PA9     USART1_RX -> PA10   （板载 USB 转串口，115200-8-N-1）
  *   蜂鸣器     -> PA8    （PA8=1 响，PA8=0 灭）
  *   七彩灯 RGB 共阳：R=PB5, G=PB0, B=PB1 -> TIM3_CH2/3/4（需 TIM3 部分重映射）
  *
  * 功能：
  *   1) 上电立即从串口输出欢迎信息与菜单 —— 打开野火串口调试助手即可看到
  *   2) 串口回显：电脑发送任意字符，下位机原样发回（回车显示为新行）
  *   3) 命令控制（回显后若匹配则执行）：
  *        '1'：七彩灯亮/灭切换（亮时八色逐个循环，每色 1 秒）
  *        '2'：蜂鸣器响/灭切换
  *        '3'：两者都关
  *        '?'：再次输出菜单
  *
  * 中断机制：
  *   接收走 USART1 的 RXNE 中断，中断里只把字节写入环形缓冲（不回显、不解析），
  *   回显与命令解析都在主循环完成，中断短小不阻塞。
  *   环形缓冲可缓存多个字节，连续快速发送也不会丢字符。
  *   彩灯换色用 SysTick 轮询 COUNTFLAG 的 1ms 时基，与串口互不干扰。
  ******************************************************************************/

/* ============ 串口环形接收缓冲（在 stm32f10x_it.c 的 USART1_IRQHandler 中写入） ============ */
#define UART_RX_BUF_SIZE  64
volatile uint8_t  g_uart_rx_buf[UART_RX_BUF_SIZE];   /* 接收缓冲区 */
volatile uint16_t g_uart_rx_head = 0;                /* 写指针：中断里更新 */
volatile uint16_t g_uart_rx_tail = 0;                /* 读指针：主循环里更新 */

/* ============ 串口参数 ============ */
#define USART1_BAUDRATE      115200
#define USART1_GPIO_CLK      RCC_APB2Periph_GPIOA
#define USART1_CLK           RCC_APB2Periph_USART1
#define USART1_TX_PIN        GPIO_Pin_9
#define USART1_RX_PIN        GPIO_Pin_10

/* ============ 蜂鸣器 ============ */
#define BEEP_PORT        GPIOA
#define BEEP_CLK         RCC_APB2Periph_GPIOA
#define BEEP_PIN         GPIO_Pin_8
#define BEEP_ON()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* ============ 七彩灯 ============ */
#define RGB_TIM          TIM3
#define RGB_TIM_CLK      RCC_APB1Periph_TIM3
#define RGB_PWM_PERIOD   255
#define COLOR_HOLD_MS    1000
#define PRINT_HINT_MS    3000              /* 每隔多久重发一次提示，确保后开调试助手也能看到 */

static const uint8_t COLOR_TABLE[8][3] =
{
    {255,   0,   0},    /* 红 */
    {255, 128,   0},    /* 橙 */
    {255, 255,   0},    /* 黄 */
    {  0, 255,   0},    /* 绿 */
    {  0, 255, 255},    /* 青 */
    {  0,   0, 255},    /* 蓝 */
    {128,   0, 255},    /* 紫 */
    {255, 255, 255}     /* 白 */
};
#define COLOR_COUNT  (sizeof(COLOR_TABLE) / sizeof(COLOR_TABLE[0]))

/* ============ 全局 1ms 时基 ============ */
static volatile uint32_t g_ms = 0;

static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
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

/* ============ 串口收发 ============ */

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

/** @brief  输出菜单（上电时、按 ? 时、周期提示时调用） */
static void USART1_PrintMenu(void)
{
    USART1_SendString("\r\n===== USART1 ECHO READY (115200 8N1) =====\r\n");
    USART1_SendString("Send any char -> echo back.\r\n");
    USART1_SendString("Cmd: 1 RGB on/off | 2 BEEP on/off | 3 all off | ? menu\r\n");
    USART1_SendString("---------------------------------------------\r\n");
}

/* ============ 外设初始化 ============ */

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

static void RGB_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);   /* PB5 -> TIM3_CH2 */

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

static void RGB_TIM3_Config(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef        TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RGB_TIM_CLK, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler     = 72 - 1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period        = RGB_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(RGB_TIM, &TIM_TimeBaseStructure);

    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_Low;   /* 共阳低电平点亮 */

    TIM_OC2Init(RGB_TIM, &TIM_OCInitStructure);         /* PB5 -> CH2 -> R */
    TIM_OC3Init(RGB_TIM, &TIM_OCInitStructure);         /* PB0 -> CH3 -> G */
    TIM_OC4Init(RGB_TIM, &TIM_OCInitStructure);         /* PB1 -> CH4 -> B */

    TIM_OC2PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(RGB_TIM, ENABLE);

    TIM_Cmd(RGB_TIM, ENABLE);
}

static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(RGB_TIM, r);
    TIM_SetCompare3(RGB_TIM, g);
    TIM_SetCompare4(RGB_TIM, b);
}

int main(void)
{
    uint8_t  led_on  = 0;                   /* 七彩灯开关：上电默认灭 */
    uint8_t  beep_on = 0;                   /* 蜂鸣器开关：上电默认灭 */
    uint8_t  color_idx = 0;
    uint32_t last_color_ms = 0;
    uint32_t last_print_ms = 0;
    uint8_t  cmd;

    SysTick_Init();
    USART1_Config();
    BEEP_GPIO_Config();
    RGB_GPIO_Config();
    RGB_TIM3_Config();

    RGB_SetColor(0, 0, 0);
    BEEP_OFF();

    /* 上电立即输出，打开串口调试助手就能看到 */
    USART1_PrintMenu();

    while (1)
    {
        Delay_1ms();                        /* 推进 1ms 时基 */

        /* ---- 串口收到字符：从环形缓冲逐个取出，先回显再判命令 ---- */
        while (g_uart_rx_tail != g_uart_rx_head)
        {
            cmd = g_uart_rx_buf[g_uart_rx_tail];
            g_uart_rx_tail = (uint16_t)((g_uart_rx_tail + 1) % UART_RX_BUF_SIZE);

            /* 回显：回车/换行统一显示为新行，其余字符原样发回 */
            if ((cmd == '\r') || (cmd == '\n'))
            {
                USART1_SendString("\r\n");
            }
            else
            {
                USART1_SendByte(cmd);
            }

            /* 命令解析（回显之后执行） */
            switch (cmd)
            {
                case '1':
                    led_on = !led_on;
                    if (led_on)
                    {
                        color_idx = 0;
                        last_color_ms = g_ms;
                        RGB_SetColor(COLOR_TABLE[0][0], COLOR_TABLE[0][1], COLOR_TABLE[0][2]);
                        USART1_SendString("\r\nRGB ON\r\n");
                    }
                    else
                    {
                        RGB_SetColor(0, 0, 0);
                        USART1_SendString("\r\nRGB OFF\r\n");
                    }
                    last_print_ms = g_ms;      /* 有交互就重置周期提示计时 */
                    break;

                case '2':
                    beep_on = !beep_on;
                    if (beep_on)
                    {
                        BEEP_ON();
                        USART1_SendString("\r\nBEEP ON\r\n");
                    }
                    else
                    {
                        BEEP_OFF();
                        USART1_SendString("\r\nBEEP OFF\r\n");
                    }
                    last_print_ms = g_ms;
                    break;

                case '3':
                    led_on = 0;
                    beep_on = 0;
                    RGB_SetColor(0, 0, 0);
                    BEEP_OFF();
                    USART1_SendString("\r\nALL OFF\r\n");
                    last_print_ms = g_ms;
                    break;

                case '?':
                    USART1_PrintMenu();
                    last_print_ms = g_ms;
                    break;

                default:
                    /* 普通字符只回显，不做其他处理 */
                    break;
            }
        }

        /* ---- 周期提示：即使上电时没开调试助手，之后打开也能看到 ---- */
        if ((g_ms - last_print_ms) >= PRINT_HINT_MS)
        {
            last_print_ms = g_ms;
            USART1_SendString("\r\n> Ready. Send 1/2/3/? for help.\r\n");
        }

        /* ---- 七彩灯：仅在点亮状态下按节拍换色 ---- */
        if (led_on && ((g_ms - last_color_ms) >= COLOR_HOLD_MS))
        {
            last_color_ms = g_ms;
            color_idx++;
            if (color_idx >= COLOR_COUNT)
            {
                color_idx = 0;
            }
            RGB_SetColor(COLOR_TABLE[color_idx][0],
                         COLOR_TABLE[color_idx][1],
                         COLOR_TABLE[color_idx][2]);
        }
    }
}

/*********************************************END OF FILE**********************/
