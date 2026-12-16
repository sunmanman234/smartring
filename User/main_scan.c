#include "stm32f10x.h"

/******************************************************************************
  * 温湿度传感器自动探测固件（诊断用）
  * 野火 F103 指南者 / STM32F103ZE
  *
  * 功能：
  *   1) 在 GPIOA/B/C 的所有引脚上自动寻找 DHT11（单总线），找到即打印温湿度
  *   2) 若找不到 DHT11，再扫描常见 I2C 引脚对，报告发现的 I2C 设备地址
  *      （SHT30=0x44/0x45, AHT20=0x38）
  *   3) 上电打印 USART1 自检
  *
  * 用法：把本文件内容覆盖到 User/main.c 编译，或直接烧 Output/dht11_scan.hex
  * 串口：USART1 115200-8-N-1（PA9/PA10）
  ******************************************************************************/

#define USART1_BAUDRATE  115200

/*==================== 延时 ====================*/
static void Delay_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
}

static void Delay_us(uint32_t us)
{
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    if (ticks == 0)
    {
        return;
    }
    SysTick->LOAD = ticks - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
}

static void Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        Delay_us(1000);
    }
}

/*==================== USART1 ====================*/
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1 | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = USART1_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

static void SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, ch);
}

static void SendStr(const char *str)
{
    while (*str)
    {
        SendByte((uint8_t)*str++);
    }
}

static void SendNum(uint16_t num)
{
    char buf[8];
    uint8_t i = 0;
    if (num == 0)
    {
        SendByte('0');
        return;
    }
    while (num > 0)
    {
        buf[i++] = (char)('0' + (num % 10));
        num /= 10;
    }
    while (i--)
    {
        SendByte((uint8_t)buf[i]);
    }
}

static void SendPort(GPIO_TypeDef *port)
{
    if (port == GPIOA) SendStr("PA");
    else if (port == GPIOB) SendStr("PB");
    else if (port == GPIOC) SendStr("PC");
    else SendStr("P?");
}

/*==================== 通用引脚模式切换 ====================*/
static void PinMode(GPIO_TypeDef *port, uint16_t pin, uint8_t output)
{
    GPIO_InitTypeDef g;
    uint32_t clk = 0;
    if (port == GPIOA) clk = RCC_APB2Periph_GPIOA;
    else if (port == GPIOB) clk = RCC_APB2Periph_GPIOB;
    else if (port == GPIOC) clk = RCC_APB2Periph_GPIOC;
    RCC_APB2PeriphClockCmd(clk, ENABLE);
    g.GPIO_Pin   = pin;
    g.GPIO_Mode  = output ? GPIO_Mode_Out_PP : GPIO_Mode_IPU;   /* 推挽输出 / 上拉输入 */
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(port, &g);
}

/*==================== DHT11 单引脚探测 ====================*/
/* retval: 0=成功, 1=无应答低, 2=无应答高, 3=校验失败 */
static uint8_t DHT_Try(GPIO_TypeDef *port, uint16_t pin, uint8_t *h, uint8_t *t)
{
    uint8_t buf[5], byte, k, b;
    uint16_t to;

    PinMode(port, pin, 1);
    GPIO_SetBits(port, pin);
    Delay_us(10);
    GPIO_ResetBits(port, pin);
    Delay_ms(20);
    GPIO_SetBits(port, pin);
    Delay_us(30);

    PinMode(port, pin, 0);   /* 上拉输入读应答 */

    to = 0;
    while (GPIO_ReadInputDataBit(port, pin) == 1)
    {
        if (++to > 300) { PinMode(port, pin, 1); GPIO_SetBits(port, pin); return 1; }
        Delay_us(1);
    }
    to = 0;
    while (GPIO_ReadInputDataBit(port, pin) == 0)
    {
        if (++to > 300) { PinMode(port, pin, 1); GPIO_SetBits(port, pin); return 2; }
        Delay_us(1);
    }

    for (b = 0; b < 5; b++)
    {
        byte = 0;
        for (k = 0; k < 8; k++)
        {
            to = 0;
            while (GPIO_ReadInputDataBit(port, pin) == 0)
            {
                if (++to > 300) break;
                Delay_us(1);
            }
            Delay_us(40);
            byte <<= 1;
            if (GPIO_ReadInputDataBit(port, pin) == 1)
            {
                byte |= 1;
            }
            to = 0;
            while (GPIO_ReadInputDataBit(port, pin) == 1)
            {
                if (++to > 300) break;
                Delay_us(1);
            }
        }
        buf[b] = byte;
    }

    PinMode(port, pin, 1);
    GPIO_SetBits(port, pin);

    if (buf[4] != (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]))
    {
        return 3;
    }
    *h = buf[0];
    *t = buf[2];
    return 0;
}

/*==================== 软件 I2C 探测 ====================*/
static GPIO_TypeDef *g_sclp, *g_sdap;
static uint16_t g_sclk, g_sdak;

static void I2C_Delay(void)
{
    Delay_us(3);
}

static void I2C_SDA_Mode(uint8_t input)
{
    GPIO_InitTypeDef g;
    uint32_t clk = (g_sdap == GPIOA) ? RCC_APB2Periph_GPIOA :
                   (g_sdap == GPIOB) ? RCC_APB2Periph_GPIOB : RCC_APB2Periph_GPIOC;
    RCC_APB2PeriphClockCmd(clk, ENABLE);
    g.GPIO_Pin   = g_sdak;
    g.GPIO_Mode  = input ? GPIO_Mode_IPU : GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(g_sdap, &g);
}

static void I2C_Start(void)
{
    I2C_SDA_Mode(0);
    GPIO_SetBits(g_sdap, g_sdak);
    GPIO_SetBits(g_sclp, g_sclk);
    I2C_Delay();
    GPIO_ResetBits(g_sdap, g_sdak);
    I2C_Delay();
    GPIO_ResetBits(g_sclp, g_sclk);
    I2C_Delay();
}

static void I2C_Stop(void)
{
    I2C_SDA_Mode(0);
    GPIO_ResetBits(g_sdap, g_sdak);
    GPIO_SetBits(g_sclp, g_sclk);
    I2C_Delay();
    GPIO_SetBits(g_sdap, g_sdak);
    I2C_Delay();
}

/* return: 0=ACK(设备存在), 1=NAK */
static uint8_t I2C_WriteByte(uint8_t d)
{
    uint8_t i, ack;
    I2C_SDA_Mode(0);
    for (i = 0; i < 8; i++)
    {
        if (d & 0x80) GPIO_SetBits(g_sdap, g_sdak);
        else GPIO_ResetBits(g_sdap, g_sdak);
        I2C_Delay();
        GPIO_SetBits(g_sclp, g_sclk);
        I2C_Delay();
        GPIO_ResetBits(g_sclp, g_sclk);
        I2C_Delay();
        d <<= 1;
    }
    I2C_SDA_Mode(1);
    I2C_Delay();
    GPIO_SetBits(g_sclp, g_sclk);
    I2C_Delay();
    ack = GPIO_ReadInputDataBit(g_sdap, g_sdak) ? 1 : 0;
    GPIO_ResetBits(g_sclp, g_sclk);
    I2C_Delay();
    return ack;
}

static void I2C_ScanPair(GPIO_TypeDef *sclp, uint16_t sclpin,
                         GPIO_TypeDef *sdap, uint16_t sdapin)
{
    uint8_t addr, ack, found = 0;
    g_sclp = sclp; g_sclk = sclpin;
    g_sdap = sdap; g_sdak = sdapin;

    PinMode(sclp, sclpin, 1);
    PinMode(sdap, sdapin, 1);
    GPIO_SetBits(sclp, sclpin);
    GPIO_SetBits(sdap, sdapin);
    Delay_us(10);

    SendStr("  I2C "); SendPort(sclp); SendNum((sclpin == GPIO_Pin_0) ? 0 :
            (sclpin == GPIO_Pin_1) ? 1 : (sclpin == GPIO_Pin_6) ? 6 :
            (sclpin == GPIO_Pin_10) ? 10 : 99);
    SendStr("/"); SendPort(sdap); SendNum((sdapin == GPIO_Pin_1) ? 1 :
            (sdapin == GPIO_Pin_7) ? 7 : (sdapin == GPIO_Pin_11) ? 11 : 99);
    SendStr(": ");

    for (addr = 0x08; addr < 0x78; addr++)
    {
        I2C_Start();
        ack = I2C_WriteByte((uint8_t)(addr << 1));
        I2C_Stop();
        if (ack == 0)
        {
            SendStr("0x");
            SendNum(addr);
            SendStr(" ");
            found = 1;
        }
    }
    if (!found)
    {
        SendStr("none");
    }
    SendStr("\r\n");
}

/*==================== 主函数 ====================*/
int main(void)
{
    GPIO_TypeDef *ports[3];
    uint16_t allpins[16];
    uint8_t p, k, h, t, r, found = 0;

    Delay_Init();
    USART1_Config();

    ports[0] = GPIOA; ports[1] = GPIOB; ports[2] = GPIOC;
    allpins[0]  = GPIO_Pin_0;  allpins[1]  = GPIO_Pin_1;  allpins[2]  = GPIO_Pin_2;
    allpins[3]  = GPIO_Pin_3;  allpins[4]  = GPIO_Pin_4;  allpins[5]  = GPIO_Pin_5;
    allpins[6]  = GPIO_Pin_6;  allpins[7]  = GPIO_Pin_7;  allpins[8]  = GPIO_Pin_8;
    allpins[9]  = GPIO_Pin_9;  allpins[10] = GPIO_Pin_10; allpins[11] = GPIO_Pin_11;
    allpins[12] = GPIO_Pin_12; allpins[13] = GPIO_Pin_13; allpins[14] = GPIO_Pin_14;
    allpins[15] = GPIO_Pin_15;

    SendStr("\r\n================================\r\n");
    SendStr("  Sensor Auto-Detect (DHT11/I2C)\r\n");
    SendStr("================================\r\n");
    SendStr("Scanning DHT11 on PA/PB/PC...\r\n");

    /* ---- 第一轮：扫描 DHT11（单总线） ---- */
    for (p = 0; p < 3; p++)
    {
        for (k = 0; k < 16; k++)
        {
            /* 跳过串口 PA9/PA10 和 SWD 调试脚 PA13/PA14/PC13~15 */
            if (ports[p] == GPIOA &&
                (allpins[k] == GPIO_Pin_9 || allpins[k] == GPIO_Pin_10 ||
                 allpins[k] == GPIO_Pin_13 || allpins[k] == GPIO_Pin_14))
            {
                continue;
            }
            if (ports[p] == GPIOC &&
                (allpins[k] == GPIO_Pin_13 || allpins[k] == GPIO_Pin_14 || allpins[k] == GPIO_Pin_15))
            {
                continue;
            }

            r = DHT_Try(ports[p], allpins[k], &h, &t);
            if (r == 0)
            {
                SendStr("[FOUND] DHT11 on ");
                SendPort(ports[p]);
                SendNum(k);
                SendStr("  Temp="); SendNum(t); SendStr("C  Humi="); SendNum(h); SendStr("%\r\n");
                found = 1;
            }
        }
    }

    if (!found)
    {
        SendStr("DHT11 not found. Scanning I2C (SHT30/AHT20)...\r\n");
        I2C_ScanPair(GPIOB, GPIO_Pin_6,  GPIOB, GPIO_Pin_7);   /* I2C1 */
        I2C_ScanPair(GPIOB, GPIO_Pin_10, GPIOB, GPIO_Pin_11);  /* I2C2 */
        I2C_ScanPair(GPIOA, GPIO_Pin_0,  GPIOA, GPIO_Pin_1);
        I2C_ScanPair(GPIOC, GPIO_Pin_0,  GPIOC, GPIO_Pin_1);
        SendStr("I2C addr: 44/45=SHT30, 38=AHT20. If found, tell me to write that driver.\r\n");
    }
    else
    {
        SendStr("Use the pin above as DATA, then flash dht11_th.hex (edit the 3 macros if not PB12).\r\n");
    }

    SendStr("=== Scan done, repeat in 10s ===\r\n");
    Delay_ms(10000);

    /* 复位后重新扫描；也可直接在此跳转回 main 循环，简化为软件复位 */
    NVIC_SystemReset();
    while (1)
    {
    }
}

/*********************************************END OF FILE**********************/
