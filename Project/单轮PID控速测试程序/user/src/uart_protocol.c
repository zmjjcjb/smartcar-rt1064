/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          uart_protocol
 * 功能描述          串口协议解析模块: 中断+FIFO接收, 解析格式 "<prefix>:ch0,ch1,...,chN\n"
 *
 * 数据格式:
 *   "<any>:ch0,ch1,ch2,...,chN\n"
 *   - <any> 和冒号可以为空, 但换行(\n)不可省略
 *   - <any> 不可以为 "image"
 *   - 换行符兼容: \n, \n\r, \r\n
 *
 * 硬件平台          RT1064DVL6A
 * 开发环境          MDK 5.33
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-21        Claude Code        first version
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "uart_protocol.h"
#include <stdio.h>   // 必须，用于 vsnprintf
#include <stdarg.h>  // 必须，用于 va_list 等可变参数宏

/*============================================================================
 * 内部宏定义
 *============================================================================*/

/** @brief "image" 前缀字符串 (用于比较, 不区分大小写暂不需要) */
#define IMAGE_PREFIX_STR            "image"
#define IMAGE_PREFIX_LEN            5

/*============================================================================
 * 静态变量
 *============================================================================*/

/** @brief UART 接收 FIFO 原始缓冲区 */
static uint8    proto_fifo_buffer[UART_PROTOCOL_FIFO_SIZE];

/** @brief UART 接收 FIFO 控制结构 */
static fifo_struct proto_fifo;

/** @brief 行缓冲区 (累积一行数据) */
static uint8    line_buffer[UART_PROTOCOL_LINE_MAX + 1];

/** @brief 行缓冲区当前写入位置 */
static uint16   line_index = 0;

/** @brief 行缓冲区是否就绪 (已收到完整行) */
static uint8    line_ready = 0;

/** @brief 解析结果 (外部通过 uart_protocol_get_data 读取) */
static uart_protocol_data_t parsed_data;

/*============================================================================
 * 内部辅助函数
 *============================================================================*/

/**
 * @brief  判断字符是否为换行符类 (LF or CR)
 * @param  ch  待判断的字符
 * @return 1=换行符  0=非换行符
 */
static inline uint8 is_newline_char(uint8 ch)
{
    return (ch == '\n' || ch == '\r');
}

/**
 * @brief  跳过行缓冲区中末尾的回车符 (\r)
 * @note   兼容 \r\n 结尾: 将末尾的 \r 从行内容中移除
 */
static void strip_trailing_cr(void)
{
    if (line_index > 0 && line_buffer[line_index - 1] == '\r')
    {
        line_index--;
        line_buffer[line_index] = '\0';
    }
}

/**
 * @brief  重置行缓冲区和解析结果
 */
static void reset_line_buffer(void)
{
    line_index = 0;
    line_ready = 0;
}

/**
 * @brief  查找字符在字符串中的位置
 * @param  str    待搜索字符串
 * @param  len    字符串长度
 * @param  ch     目标字符
 * @return 字符位置 (0~len-1); 未找到返回 len
 */
static uint16 find_char(const uint8 *str, uint16 len, uint8 ch)
{
    uint16 i;
    for (i = 0; i < len; i++)
    {
        if (str[i] == ch)
        {
            return i;
        }
    }
    return len;
}

/**
 * @brief  将字符串片段转为 int32 整数
 * @param  str     字符串指针
 * @param  len     字符串长度
 * @param  value   输出值指针
 * @return 1=转换成功  0=失败 (空串或非数字)
 */
static uint8 string_to_int32(const uint8 *str, uint16 len, int32 *value)
{
    uint16 i;
    int32  result = 0;
    uint8  negative = 0;

    if (len == 0)
    {
        return 0;
    }

    i = 0;

    /* 处理负号 */
    if (str[0] == '-')
    {
        if (len == 1)   /* 单独的负号无效 */
        {
            return 0;
        }
        negative = 1;
        i = 1;
    }
    /* 处理正号 */
    else if (str[0] == '+')
    {
        if (len == 1)   /* 单独的正号无效 */
        {
            return 0;
        }
        i = 1;
    }

    /* 逐位转换 */
    for (; i < len; i++)
    {
        if (str[i] < '0' || str[i] > '9')
        {
            return 0;   /* 非法字符 */
        }
        result = result * 10 + (str[i] - '0');
    }

    *value = negative ? -result : result;
    return 1;
}

/**
 * @brief  将字符串片段转为 float 浮点数
 * @param  str    字符串指针
 * @param  len    字符串长度
 * @param  value  输出值指针
 * @return 1=转换成功  0=失败 (空串或非数字)
 */
static uint8 string_to_float(const uint8 *str, uint16 len, float *value)
{
    uint16 i = 0;
    float result = 0.0f;
    float fraction = 1.0f;
    uint8 negative = 0;
    uint8 has_decimal = 0;
    uint8 valid_digits = 0;

    if (len == 0) return 0;

    /* 处理正负号 */
    if (str[0] == '-')
    {
        negative = 1;
        i = 1;
    }
    else if (str[0] == '+')
    {
        i = 1;
    }

    /* 逐位转换，支持小数点 */
    for (; i < len; i++)
    {
        if (str[i] == '.')
        {
            if (has_decimal) return 0; /* 遇到多个小数点视为非法 */
            has_decimal = 1;
        }
        else if (str[i] >= '0' && str[i] <= '9')
        {
            valid_digits = 1;
            if (has_decimal)
            {
                fraction *= 0.1f;
                result = result + (str[i] - '0') * fraction;
            }
            else
            {
                result = result * 10.0f + (str[i] - '0');
            }
        }
        else
        {
            return 0; /* 包含字母或其他非法字符 */
        }
    }

    if (!valid_digits) return 0; /* 防止只发了 "-" 或 "." */

    *value = negative ? -result : result;
    return 1;
}

/**
 * @brief  检查前缀是否为 "image" (精确匹配, 区分大小写)
 * @param  str    前缀字符串
 * @param  len    前缀长度
 * @return 1=是 image 前缀  0=否
 */
static uint8 is_image_prefix(const uint8 *str, uint16 len)
{
    uint16 i;
    const uint8 image_str[] = IMAGE_PREFIX_STR;

    if (len != IMAGE_PREFIX_LEN)
    {
        return 0;
    }

    for (i = 0; i < IMAGE_PREFIX_LEN; i++)
    {
        if (str[i] != image_str[i])
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief  解析一行数据
 * @param  line  行缓冲区 (以 '\0' 结尾)
 * @param  len   有效数据长度
 *
 * 格式: "[prefix]:ch0,ch1,...,chN"
 * - 冒号前为可选前缀 (可为空)
 * - 冒号后为逗号分隔的整数通道值
 * - 如果没有冒号, 则整个字符串作为通道值解析 (无前缀)
 */
static void parse_line(const uint8 *line, uint16 len)
{
    uint16 colon_pos;
    uint16 data_start;
    uint16 prefix_len;
    uint16 data_len;
    uint16 i, seg_start;
    uint8  ch_count = 0;

    /* 清空解析结果 */
    for (i = 0; i < UART_PROTOCOL_PREFIX_MAX; i++)
    {
        parsed_data.prefix[i] = '\0';
    }
    for (i = 0; i < UART_PROTOCOL_CHANNEL_MAX; i++)
    {
        parsed_data.channels[i] = 0;
    }
    parsed_data.channel_count = 0;
    parsed_data.new_data = 0;

    /* 忽略空行 */
    if (len == 0)
    {
        return;
    }

    /* 查找冒号位置 */
    colon_pos = find_char(line, len, ':');

    if (colon_pos < len)
    {
        /* 有冒号: 提取前缀 */
        prefix_len = colon_pos;
        data_start = colon_pos + 1;
    }
    else
    {
        /* 无冒号且整行为非数字 → 当作纯前缀命令 (如 "stop", "at_show")
           否则整个行就是通道数据, 无前缀 */
        if (string_to_float(line, len, &parsed_data.channels[0]))
        {
            /* 纯数字行: 作为通道数据 */
            prefix_len = 0;
            data_start = 0;
        }
        else
        {
            /* 非数字行: 整行作为前缀, 无通道数据 */
            prefix_len = len;
            if (prefix_len >= UART_PROTOCOL_PREFIX_MAX)
                prefix_len = UART_PROTOCOL_PREFIX_MAX - 1;
            for (i = 0; i < prefix_len; i++)
                parsed_data.prefix[i] = (uint8)line[i];
            parsed_data.prefix[prefix_len] = '\0';
            parsed_data.channel_count = 0;
            parsed_data.new_data = 1;
            return;
        }
    }

    /* 处理前缀: 忽略 "image" 前缀的数据行 */
    if (prefix_len > 0)
    {
        if (is_image_prefix(line, prefix_len))
        {
            return; /* "image" 前缀用于图片数据, 此处跳过 */
        }

        /* 复制前缀 (截断到最大长度) */
        if (prefix_len >= UART_PROTOCOL_PREFIX_MAX)
        {
            prefix_len = UART_PROTOCOL_PREFIX_MAX - 1;
        }
        for (i = 0; i < prefix_len; i++)
        {
            parsed_data.prefix[i] = (uint8)line[i];
        }
        parsed_data.prefix[prefix_len] = '\0';
    }

    /* 解析通道数据: 逗号分隔的整数 */
    data_len = len - data_start;
    if (data_len == 0)
    {
        /* 有冒号但没有数据 (如 "cmd:") — 视为 0 个通道 */
        parsed_data.new_data = 1;
        return;
    }

    seg_start = 0;
    for (i = 0; i <= data_len && ch_count < UART_PROTOCOL_CHANNEL_MAX; i++)
    {
        /* 遇到逗号或字符串末尾时, 提取一个通道值 */
        if (i == data_len || line[data_start + i] == ',')
        {
            uint16 seg_len = i - seg_start;

            /* 跳过空字段 (连续逗号 或 尾部逗号) */
            if (seg_len > 0)
            {
                if (string_to_float(&line[data_start + seg_start], seg_len,
                                    &parsed_data.channels[ch_count]))
                {
                    ch_count++;
                }
                /* 非数字字段静默忽略 (但 ch_count 不加) */
            }
            seg_start = i + 1;  /* 跳过逗号 */
        }
    }
    parsed_data.channel_count = ch_count;
    parsed_data.new_data = 1;
}

/*============================================================================
 * 公开函数
 *============================================================================*/

/**
 * @brief  初始化串口协议模块
 */
void uart_protocol_init(void)
{
    /* 初始化 FIFO 缓冲 */
    fifo_init(&proto_fifo, FIFO_DATA_8BIT, proto_fifo_buffer, UART_PROTOCOL_FIFO_SIZE);

    /* 初始化行缓冲区 */
    reset_line_buffer();

    /* 清空解析结果 */
    {
        uint8 i;
        for (i = 0; i < UART_PROTOCOL_PREFIX_MAX; i++)
            parsed_data.prefix[i] = '\0';
        for (i = 0; i < UART_PROTOCOL_CHANNEL_MAX; i++)
            parsed_data.channels[i] = 0;
    }
    parsed_data.channel_count = 0;
    parsed_data.new_data = 0;

    /* 初始化 UART */
    uart_init(UART_PROTOCOL_INDEX, UART_PROTOCOL_BAUDRATE,
              UART_PROTOCOL_TX_PIN, UART_PROTOCOL_RX_PIN);

    /* 使能接收中断 */
    uart_rx_interrupt(UART_PROTOCOL_INDEX, ZF_ENABLE);

    /* 设置中断优先级 */
    interrupt_set_priority(UART_PROTOCOL_PRIORITY, 0);
}

/**
 * @brief  串口接收中断处理 (在对应 LPUARTx_IRQHandler 中调用)
 *
 * @note   每次接收中断触发时调用一次, 从 UART 数据寄存器读取一个字节
 *         使用 uart_query_byte() 非阻塞查询方式读取
 *         读取到的字节写入 FIFO 缓冲区
 */
void uart_protocol_rx_handler(void)
{
    uint8 byte;

    /* 非阻塞查询: 有数据返回 TRUE, 无数据返回 FALSE */
    if (uart_query_byte(UART_PROTOCOL_INDEX, &byte))
    {
        fifo_write_buffer(&proto_fifo, &byte, 1);
    }
}

/**
 * @brief  协议轮询 (主循环调用)
 *
 * @note   从 FIFO 中逐个读取字节, 按换行符分割成完整行
 *         收到完整行后调用 parse_line() 解析
 *         兼容 \n, \r\n, \n\r 三种换行格式
 *
 *         状态机逻辑:
 *         - 收到 \n: 完成一行 (丢弃该字符, 行内容不含换行符)
 *         - 收到 \r: 完成一行, 但需要跳过紧接的 \n (兼容 \r\n)
 *         - 其他字符: 追加到行缓冲区
 */
void uart_protocol_poll(void)
{
    uint32 fifo_count;
    uint8  byte;
    uint8  i;
    static uint8 skip_next_lf = 0;  /* 用于处理 \r\n 中的 \n */

    fifo_count = fifo_used(&proto_fifo);
    if (fifo_count == 0)
    {
        return;
    }

    for (i = 0; i < fifo_count; i++)
    {
        /* 从 FIFO 读取一个元素 (仅读取, 不清除) */
        if (fifo_read_element(&proto_fifo, &byte, FIFO_READ_AND_CLEAN) != FIFO_SUCCESS)
        {
            break;
        }

        /* --- 换行符处理 --- */
        if (byte == '\n')
        {
            /* \n: 完成一行
             * 如果是 \r\n 中的 \n (上一字节是 \r), 行缓冲区已经处理完毕
             * 但这里 byte=='\n' 时 skip_next_lf 不生效 (skip_next_lf 用于跳过 \r 后的 \n)
             */
            if (skip_next_lf)
            {
                /* 这是 \r\n 中的 \n, 忽略它 (行已在 \r 处完成) */
                skip_next_lf = 0;
                continue;
            }

            /* 正常的 \n 行结束 */
            strip_trailing_cr();            /* 去掉可能的前置 \r */
            line_buffer[line_index] = '\0';
            line_ready = 1;
            parse_line(line_buffer, line_index);
            reset_line_buffer();
        }
        else if (byte == '\r')
        {
            /* \r: 完成一行 (兼容 \r 和 \r\n)
             * 先完成当前行, 然后标记需要跳过紧接着的 \n */
            strip_trailing_cr();            /* 去掉可能的前置 \r (连续 \r\r 的情况) */
            line_buffer[line_index] = '\0';
            line_ready = 1;
            parse_line(line_buffer, line_index);
            reset_line_buffer();

            /* 标记: 下一个 \n 需要被跳过 (兼容 \r\n) */
            skip_next_lf = 1;
        }
        else
        {
            /* 普通字符 */
            skip_next_lf = 0;   /* 非换行符, 清除跳过标志 */

            if (line_index < UART_PROTOCOL_LINE_MAX)
            {
                line_buffer[line_index++] = byte;
            }
            /* 超过最大行长则丢弃 (防止溢出) */
        }
    }
}

/**
 * @brief  获取最新解析数据
 */
const uart_protocol_data_t* uart_protocol_get_data(void)
{
    return &parsed_data;
}

/**
 * @brief  消费已读取的数据 (清除 new_data 标志)
 */
void uart_protocol_consume(void)
{
    parsed_data.new_data = 0;
}

/**
 * @brief  发送字符串
 */
void uart_protocol_send_string(const char *str)
{
    uart_write_string(UART_PROTOCOL_INDEX, str);
}

/**
 * @brief  发送格式化通道数据 (用于调试)
 */
void uart_protocol_send_channels(const uart_protocol_data_t *data)
{
    uint8 i;
    char buf[16];

    if (data == NULL)
    {
        return;
    }

    /* 发送前缀 */
    if (data->prefix[0] != '\0')
    {
        uart_write_string(UART_PROTOCOL_INDEX, (const char *)data->prefix);
        uart_write_string(UART_PROTOCOL_INDEX, ":");
    }

    /* 发送各通道值 */
    for (i = 0; i < data->channel_count; i++)
    {
        if (i > 0)
        {
            uart_write_byte(UART_PROTOCOL_INDEX, ',');
        }

        /* 简易整数转字符串并发送 */
        {
            int32 val = data->channels[i];
            uint8  pos = 0;
            uint8  j;

            if (val < 0)
            {
                uart_write_byte(UART_PROTOCOL_INDEX, '-');
                val = -val;
            }
            else if (val == 0)
            {
                uart_write_byte(UART_PROTOCOL_INDEX, '0');
                continue;
            }

            /* 从低位到高位填入 buf */
            while (val > 0 && pos < sizeof(buf))
            {
                buf[pos++] = '0' + (val % 10);
                val /= 10;
            }

            /* 反转输出 */
            for (j = pos; j > 0; j--)
            {
                uart_write_byte(UART_PROTOCOL_INDEX, buf[j - 1]);
            }
        }
    }

    uart_write_byte(UART_PROTOCOL_INDEX, '\r');
    uart_write_byte(UART_PROTOCOL_INDEX, '\n');
}

void uart_protocol_printf(const char *format, ...)
{
    // 定义一个局部缓冲区，128字节通常足够应对大多数单行指令
    // 如果你的内存非常紧张（如 8051 单片机），可以适当改小至 64
    char tx_buffer[128]; 
    
    va_list args;
    
    // 1. 初始化可变参数列表
    va_start(args, format);
    
    // 2. 将格式化后的字符串安全地写入缓冲区，vsnprintf 会自动防止数组越界
    vsnprintf(tx_buffer, sizeof(tx_buffer), format, args);
    
    // 3. 结束可变参数获取
    va_end(args);
    
    // 4. 调用你原有的底层字符串发送函数将其发出去
    uart_protocol_send_string(tx_buffer);
}
