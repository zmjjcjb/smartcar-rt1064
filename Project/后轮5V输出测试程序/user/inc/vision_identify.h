/*********************************************************************************************************************
 * 文件名称          vision_identify
 * 功能描述          右摄(OpenART camera2_pattern.py) 串口识别收发
 *
 * 协议 (与 camera2_pattern.py / main.py 一致):
 *   物理: UART2 9600, 默认 TX=B18 RX=B19
 *   MCU → CAM: 1 字节
 *     0x01  卡通识别 (箱子, 返回 @A~@J)
 *     0x02  数字识别 (目标, 返回 @0~@9)
 *   CAM → MCU: @X\r\n (X = 单字符结果)
 *
 * 使用:
 *   vision_identify_init();
 *   vision_identify_request(VISION_ID_CARTOON 或 VISION_ID_DIGIT);
 *   ret = vision_identify_wait_result(buf, timeout_ms);
 ********************************************************************************************************************/

#ifndef _vision_identify_h_
#define _vision_identify_h_

#include "zf_common_typedef.h"

/* UART4 C16/C17 @ 9600 */
#define VISION_ID_UART_INDEX        (UART_4)
#define VISION_ID_UART_BAUD         (9600)
#define VISION_ID_UART_TX_PIN       (UART4_TX_C16)
#define VISION_ID_UART_RX_PIN       (UART4_RX_C17)
#define VISION_ID_UART_IRQN         (LPUART4_IRQn)

/* 识别类型 */
#define VISION_ID_CARTOON           (0x01)  /* 箱子图案 → @A~@J */
#define VISION_ID_DIGIT             (0x02)  /* 目标图案 → @0~@9 */

void    vision_identify_init(void);
void    vision_identify_rx_handler(void);

/**
 * @brief  向摄像头发识别命令
 * @param  type  VISION_ID_CARTOON 或 VISION_ID_DIGIT
 */
void    vision_identify_request(uint8 type);

/**
 * @brief  阻塞等待识别结果
 * @param  result    [out] 收到的字符 (如 'A' 或 '3')
 * @param  timeout_ms 超时
 * @return 0=成功, 1=超时, 2=格式错
 */
uint8   vision_identify_wait_result(char *result, uint16 timeout_ms);

#endif /* _vision_identify_h_ */
