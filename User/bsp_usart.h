/*
 * bsp_usart.h —— USART1 串口（115200）驱动
 * TX=PA9 / RX=PA10，中断方式收发，命令入环形队列。
 */
#ifndef __BSP_USART_H
#define __BSP_USART_H

#include <stdint.h>
#include "bsp_reg.h"   /* CMD_BUF_SIZE / TX_BUF_SIZE 等常量 */

/* 命令环形队列：供 uart_task 取字符 */
extern volatile uint8_t  g_cmd_buf[CMD_BUF_SIZE];
extern volatile uint32_t g_cmd_head, g_cmd_tail;

void USART1_Init(void);
void uart_puts(const char *s);
void uart_put_u32(uint32_t v);

#endif /* __BSP_USART_H */
