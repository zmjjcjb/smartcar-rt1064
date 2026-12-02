/*********************************************************************************************************************
 * 文件名称          vision_map
 * 功能描述          左摄(OpenART map) 串口建图收发
 *
 * 协议 (与 04_视觉识别/camera1_map.py、main.py 同风格):
 *   物理: UART4 9600, 默认 TX=C16 RX=C17 (可改宏)
 *   MCU → CAM: 1 字节
 *     0x01  SCAN  建图并发送
 *     0x02  RESEND 重发缓存
 *   CAM → MCU: @行 + \r\n
 *     @S
 *     @################   ×12 行, 每行 '@' + 16 字符
 *     @E
 *     @M + 192 字符       (可选压缩行, 可忽略)
 *   字符: #墙 -空 $箱 .目标
 ********************************************************************************************************************/

#ifndef _vision_map_h_
#define _vision_map_h_

#include "zf_common_typedef.h"

#define VISION_MAP_ROWS             (12)
#define VISION_MAP_COLS             (16)

/* UART1 B12/B13 @ 9600; 备选 D0/D1 */
#define VISION_MAP_UART_INDEX       (UART_1)
#define VISION_MAP_UART_BAUD        (9600)
#define VISION_MAP_UART_TX_PIN      (UART1_TX_B12)
#define VISION_MAP_UART_RX_PIN      (UART1_RX_B13)
#define VISION_MAP_UART_IRQN        (LPUART1_IRQn)

#define VISION_MAP_CMD_SCAN         (0x01)
#define VISION_MAP_CMD_RESEND       (0x02)

#define VISION_CELL_EMPTY           (0)
#define VISION_CELL_WALL            (1)
#define VISION_CELL_BOX             (2)
#define VISION_CELL_TARGET          (3)

typedef enum
{
    VISION_MAP_ST_IDLE = 0,
    VISION_MAP_ST_WAIT,         /* 已发命令, 尚未收到 @S */
    VISION_MAP_ST_RECV,         /* 已见 @S, 收行中 */
    VISION_MAP_ST_OK,
    VISION_MAP_ST_ERR,
} vision_map_state_e;

/* 诊断计数 (mapdiag 打印) */
typedef struct
{
    uint32  rx_bytes;           /* 中断收到的总字节 */
    uint32  tx_cmds;            /* 已发出的命令次数 */
    uint32  lines_total;        /* 解析到的完整行数 */
    uint32  lines_map_row;      /* 有效 16 字符地图行 */
    uint32  seen_S;             /* 见到 @S 次数 */
    uint32  seen_E;             /* 见到 @E 次数 */
    uint32  seen_M;             /* 见到 @M 次数 */
    uint32  seen_other;         /* 其它行 */
    uint8   last_cmd;           /* 最后发送的命令字节 */
    uint8   last_rx;            /* 最后收到的字节 */
    uint8   rows_got;           /* 当前帧已收地图行 0..12 */
    uint8   waiting;            /* 是否在等回图 */
    uint16  wait_ms;            /* 已等待 ms (需 tick) */
    vision_map_state_e state;
} vision_map_diag_t;

void    vision_map_init(void);
void    vision_map_rx_handler(void);
void    vision_map_poll(void);

void    vision_map_request_scan(void);
void    vision_map_request_resend(void);

uint8   vision_map_is_ready(void);
vision_map_state_e vision_map_get_state(void);
void    vision_map_consume(void);

const char *vision_map_get_chars(void);
const uint8 (*vision_map_get_grid(void))[VISION_MAP_COLS];

void    vision_map_print(void);
void    vision_map_print_diag(void);     /* 收发诊断 */
void    vision_map_tick_ms(uint16 elapsed_ms);

/** 阻塞等待结果: 1=OK 0=失败/超时; 内部 poll+delay+进度打印 */
uint8   vision_map_wait_result(uint16 timeout_ms);

/**
 * @brief  硬件环回自检: 短接 TX-RX 后调用
 *         发 0xA5 看能否收到; 1=环通 0=失败
 */
uint8   vision_map_loopback_test(void);

#define VISION_MAP_TIMEOUT_MS       (8000)

#endif /* _vision_map_h_ */
