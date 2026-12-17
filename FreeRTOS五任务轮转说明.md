# FreeRTOS 五任务时间片轮转 使用说明（第三版 · 野火模块化工程结构）

## 〇、这一版改了什么

按你给的截图（野火 `Task09_FreeRTOSMulti` 结构），把之前**全塞在一个 main.c** 的
代码重构成标准的模块化工程：

1. **Keil 工程分组**（打开工程后 Project 栏可见）：
   - `CMSIS` / `FWLB`（标准库与内核启动）
   - `USER`：`main.c` + `bsp_*.c`（外设驱动）+ `*_task.c`（五个任务）+ `app_config.c`（全局）
   - `FreeRTOS/src`：tasks.c / queue.c / list.c / heap_4.c
   - `FreeRTOS/port`：port.c / FreeRTOSConfig.h
2. **外设驱动拆到 bsp 层**：LED、蜂鸣器、按键EXTI、串口、DHT11、延时各自独立 `.c/.h`。
3. **五个任务各自独立文件**：led_task.c / beep_task.c / key_task.c / uart_task.c / dht11_task.c。
4. **共享状态集中**：`app_config.c/.h` 统一管理开关标志、运行计数、任务参数。

功能与上一版完全等价——编译大小 Code=7288（上一版 7260），只多了模块化带来的少量开销。

> 备份：单文件版 → `User\main_freertos_singlefile_backup.c`；裸机版 → `User\main_backup_baremetal.c`。

## 一、这是什么

STM32F103ZE（野火指南者）+ FreeRTOS v9.0.0，实现五个**同级任务**、各工作 10ms 后轮转：

- 五任务同优先级 `tskIDLE_PRIORITY+3`
- `configTICK_RATE_HZ = 100` → 1 tick = 10ms
- 每个任务 `做事 → vTaskDelay(10ms)` 主动让出 → 同优先级每 10ms 轮转一次
- `configUSE_PREEMPTION=1` + `configUSE_TIME_SLICING=1` 兜底
- 顺序：`LED → 蜂鸣器 → 按键 → 串口 → DHT11 → …` 循环

五个任务：
1. **LED** — RGB 七色灯，亮 500ms / 灭 500ms 交替，每轮换色
2. **蜂鸣器** — PA8/TIM1_CH1 输出 2kHz PWM，按命令开/关
3. **按键控制** — K1(PA0) 开关灯、K2(PC13) 开关蜂鸣器（EXTI 中断置标志，任务里消抖）
4. **串口控制** — 115200 命令解析 + 每秒打印轮转计数
5. **DHT11 传感器** — 每 2 秒读温湿度并打印（PE6/PE4 自动识别）

## 二、关于"参考资料"

你的电脑上（资料库、桌面、压缩包）都**没有**找到名为"FreeRTOS参考资料"的文件。
本实现采用官方标准 **FreeRTOS v9.0.0** 内核（Cortex-M3 / Keil RVDS 端口）。
若之后找到那份资料且有特殊约定（版本/API/命名），发我即可按资料调整。

## 三、文件清单与工程结构

```
Project\RVMDK（uv4）\iSO-STM32.uvprojx   ← 用 Keil5 打开这个（原工程，已配置好）
User\
  main.c            ← 只做：时钟初始化 + 调用 bsp 初始化 + 创建5任务 + 启动调度器
  app_config.c/.h   ← 全局共享标志、任务参数
  bsp_reg.h         ← 公共寄存器定义
  bsp_led.c/.h      ← RGB 彩灯
  bsp_beep.c/.h     ← 蜂鸣器
  bsp_exti.c/.h     ← 按键外部中断
  bsp_usart.c/.h    ← 串口
  bsp_dht11.c/.h    ← DHT11
  bsp_delay.c/.h    ← DWT 微秒延时
  led_task.c/.h
  beep_task.c/.h
  key_task.c/.h
  uart_task.c/.h
  dht11_task.c/.h
FreeRTOS\           ← v9.0.0 内核（src 组 + port 组）
Output\Hex_ZH.hex   ← 已编译好的可烧录固件
```

## 四、如何编译 / 烧录

1. **直接烧录**：J-Flash 打开 `Output\Hex_ZH.hex`，Target → Program。
2. **Keil 编译**：打开 `iSO-STM32.uvprojx`，F7 编译，F8 下载。
   - 已验证：**0 Error(s), 0 Warning(s)**
   - 程序大小：Code=7288, RO=400, RW=136, ZI=18176

## 五、如何验证"五任务确实在轮流跑"

串口（115200 / 8-N-1）上电后每秒打印一行：

```
[RR-10ms] LED=99 BEEP=99 KEY=99 UART=99 DHT11=99
```

五个数是各任务获得的**时间片次数**，基本相等（每秒约 100 次）即证明公平轮转。
（DHT11 读取传感器时会短暂挂起调度，计数可能略少几次，属正常。）

## 六、串口命令 / 按键

| 发送 | 动作 |
| ---- | ---- |
| `1` | LED 亮（彩虹闪烁：亮 500ms / 灭 500ms） |
| `2` | LED 灭 |
| `3` | 蜂鸣器响 |
| `4` | 蜂鸣器停 |
| `0` | 全部关闭 |

按键等效：K1 开关灯，K2 开关蜂鸣器。

## 七、想改回原来的裸机程序

原裸机 main.c 备份在 `User\main_backup_baremetal.c`。
工程备份在 `Project\RVMDK（uv4）\iSO-STM32.uvprojx.bak_before_freertos`（配置 FreeRTOS 之前的版本）。

## 八、关键参数在哪改

- 时间片长度：`FreeRTOS\FreeRTOSConfig.h` 的 `configTICK_RATE_HZ`（100=10ms）
- 开关时间片轮转：同文件 `configUSE_TIME_SLICING`
- 任务优先级 / 栈大小：`User\main.c` 末尾五个 `xTaskCreate(...)`；栈深度宏在 `app_config.h`
- 每个任务让出时间：各 `*_task.c` 末尾 `vTaskDelay(pdMS_TO_TICKS(TASK_SLICE_MS))`，`TASK_SLICE_MS` 在 `app_config.h`

## 九、备份文件说明

| 文件 | 内容 |
| ---- | ---- |
| `User\main_freertos_singlefile_backup.c` | 重构前的单文件版 FreeRTOS 程序 |
| `User\main_backup_baremetal.c` | 最初的裸机程序 |
| `Project\...\iSO-STM32.uvprojx.bak_before_freertos` | 配置 FreeRTOS 之前的原工程 |
