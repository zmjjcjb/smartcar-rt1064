/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          uart_protocol
 * 功能描述          串口协议解析模块: 中断+FIFO接收, 解析格式 "<prefix>:ch0,ch1,...,chN\n"
 *
 * 数据格式说明:
 *   "<any>:ch0,ch1,ch2,...,chN\n"
 *   - <any> 和冒号可以为空, 但换行(\n)不可省略
 *   - <any> 不可以为 "image" (该前缀用于解析图片数据)
 *   - \n 也可以为 \n\r 或 \r\n
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 开发环境          IAR 8.32.4 or MDK 5.33
 * 官方网站          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-21        Claude Code        first version: UART protocol parser
 ********************************************************************************************************************/

#ifndef _uart_protocol_h_
#define _uart_protocol_h_

#include "zf_common_typedef.h"

/*============================================================================
 * 配置宏 (用户可根据实际接线修改)
 *============================================================================*/

/** @brief 数据接收串口编号 (UART_1~UART_6, UART_8)
 *  UART_1 (B12=TX, B13=RX), 与 debug 共用引脚, 此处替代 debug_init */
#define UART_PROTOCOL_INDEX         (UART_1)

/** @brief 数据串口波特率 */
#define UART_PROTOCOL_BAUDRATE      (115200)

/** @brief 数据串口 TX 引脚 (B12) */
#define UART_PROTOCOL_TX_PIN        (UART1_TX_B12)

/** @brief 数据串口 RX 引脚 (B13) */
#define UART_PROTOCOL_RX_PIN        (UART1_RX_B13)

/** @brief 数据串口中断优先级 (0=最高) */
#define UART_PROTOCOL_PRIORITY      (LPUART1_IRQn)

/** @brief FIFO 接收缓冲区大小 (字节) */
#define UART_PROTOCOL_FIFO_SIZE     (256)

/** @brief 单行最大字符数 (不含换行符) */
#define UART_PROTOCOL_LINE_MAX      (128)

/** @brief 每行最大通道数 (ch0~chN 的数量) */
#define UART_PROTOCOL_CHANNEL_MAX   (16)

/** @brief 前缀字符串最大长度 */
#define UART_PROTOCOL_PREFIX_MAX    (16)

/*============================================================================
 * 类型定义
 *============================================================================*/

/** @brief 协议解析结果结构体 */
typedef struct
{
    uint8   prefix[UART_PROTOCOL_PREFIX_MAX];  /**< 冒号前的前缀字符串 (可为空)     */
    float   channels[UART_PROTOCOL_CHANNEL_MAX];/**< 解析后的通道值数组              */
    uint8   channel_count;                      /**< 实际通道数量 (how many valid)  */
    uint8   new_data;                           /**< 新数据标志: 1=有新数据待读取   */
} uart_protocol_data_t;

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化串口协议模块 (UART + FIFO + 接收中断)
 * @note   调用后自动使能指定串口的接收中断
 *         需在 clock_init() 和 interrupt_global_enable() 之后调用
 */
void    uart_protocol_init              (void);

/**
 * @brief  串口接收中断处理函数 (放入对应 LPUARTx_IRQHandler 中调用)
 * @note   由 ISR 调用, 读取一个字节写入 FIFO
 *         例如: 在 LPUART3_IRQHandler 中调用此函数
 */
void    uart_protocol_rx_handler        (void);

/**
 * @brief  协议轮询函数 (主循环中周期调用)
 * @note   从 FIFO 中提取完整行, 按格式解析并存储结果
 *         建议每 1~10ms 调用一次
 */
void    uart_protocol_poll              (void);

/**
 * @brief  获取最新解析的数据
 * @return uart_protocol_data_t* 指向内部数据结构的指针 (会随下次解析更新)
 * @note   读取前应检查返回值中的 new_data 标志
 *         数据在下次 poll 成功解析前保持有效
 */
const uart_protocol_data_t* uart_protocol_get_data (void);

/**
 * @brief  发送字符串 (用于应答/调试)
 * @param  str  以 '\0' 结尾的字符串
 */
void    uart_protocol_send_string       (const char *str);

/**
 * @brief  消费已读取的数据 (清除 new_data 标志, 防止重复处理)
 */
void    uart_protocol_consume           (void);

/**
 * @brief  发送格式化的通道数据 (用于调试回显)
 */
void    uart_protocol_send_channels     (const uart_protocol_data_t *data);

/**
 * @brief  串口格式化发送函数 (类似printf)
 * @param  format  格式化字符串 (如 "%d,%d,%d\r\n")
 * @param  ...     可变参数列表
 */
void uart_protocol_printf(const char *format, ...);

#endif /* _uart_protocol_h_ */
