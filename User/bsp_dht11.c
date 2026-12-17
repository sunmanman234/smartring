/*
 * bsp_dht11.c —— DHT11 单总线驱动（PE6/PE4 自动识别）
 * 时序用 DWT 周期计数器，调用前需保证调度被挂起（由 dht11_task 负责）。
 */
#include "bsp_reg.h"
#include "bsp_dht11.h"

uint32_t g_dht_sel;                       /* 0=PE6  1=PE4 */
static uint32_t s_mask, s_shift;

static void dht_select(uint32_t idx)
{
    if (idx == 0UL) { s_mask=(1UL<<6); s_shift=24UL; }  /* PE6 */
    else            { s_mask=(1UL<<4); s_shift=16UL; }  /* PE4 */
}
static void dht_bus_release(void)
{
    GPIOE->BSRR = s_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << s_shift);
    GPIOE->CRL |=  ((uint32_t)0x8UL << s_shift);        /* 上拉输入 */
}
static void dht_bus_low(void)
{
    GPIOE->BRR = s_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << s_shift);
    GPIOE->CRL |=  ((uint32_t)0x3UL << s_shift);        /* 推挽输出 50MHz */
}
static void dht_delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}
static int dht_wait_level(uint32_t level, uint32_t timeout)
{
    uint32_t start = DWT_CYCCNT;
    while (((GPIOE->IDR & s_mask) != 0UL) != (level != 0UL))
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
    while (((GPIOE->IDR & s_mask) != 0UL) == (level != 0UL))
    {
        if ((uint32_t)(DWT_CYCCNT - start) >= timeout) return 0;
    }
    *elapsed = (uint32_t)(DWT_CYCCNT - start);
    return 1;
}
static uint8_t dht11_read_raw(uint8_t *buf)
{
    uint32_t i, dur;
    uint8_t byte = 0u, idx = 0u;
    uint32_t sum;
    dht_bus_low(); dht_delay_cycles(DHT_20MS); dht_bus_release();
    if (dht_measure_level(0UL, DHT_200US, &dur) == 0) return 0u;
    if ((dur < DHT_RES_LOW_MIN) || (dur > DHT_RES_LOW_MAX)) return 0u;
    if (dht_measure_level(1UL, DHT_200US, &dur) == 0) return 0u;
    if ((dur < DHT_RES_HIGH_MIN) || (dur > DHT_RES_HIGH_MAX)) return 0u;
    for (i = 0UL; i < 40UL; i++)
    {
        if (dht_measure_level(0UL, DHT_200US, &dur) == 0) return 0u;
        if (dht_measure_level(1UL, DHT_200US, &dur) == 0) return 0u;
        byte <<= 1;
        if (dur > DHT_ONE_MIN) byte |= 1u;
        if ((i & 7UL) == 7UL) { buf[idx] = byte; idx++; byte = 0u; }
    }
    sum = ((uint32_t)buf[0]+buf[1]+buf[2]+buf[3]) & 0xFFUL;
    return (sum == (uint32_t)buf[4]) ? 1u : 0u;
}

void DHT11_Init(void)
{
    RCC->APB2ENR |= GPIOE_EN;
    DEMCR |= (1UL << 24);
    DWT_CYCCNT = 0UL;
    DWT_CTRL |= 1UL;
    g_dht_sel = 0UL;
    dht_select(0UL); dht_bus_release();
    dht_select(1UL); dht_bus_release();
    dht_select(g_dht_sel);
}

uint8_t DHT11_Read(uint8_t *buf)
{
    uint32_t first = g_dht_sel, second = (g_dht_sel==0UL)?1UL:0UL;
    dht_select(first);
    if (dht11_read_raw(buf) != 0u) return 1u;
    dht_select(second);
    if (dht11_read_raw(buf) != 0u) { g_dht_sel = second; dht_select(second); return 1u; }
    dht_select(first);
    return 0u;
}

const char *DHT11_PortName(void)
{
    return (g_dht_sel==0UL) ? "[DHT11] OUT=PE6(JP4 IO2)\r\n" : "[DHT11] OUT=PE4(E4)\r\n";
}
