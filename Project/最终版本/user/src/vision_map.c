/*********************************************************************************************************************
 * 文件名称          vision_map
 * 功能描述          左摄地图 UART: 发 SCAN, 收 @S+12行+@E; 带收发诊断
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "vision_map.h"
#include "uart_protocol.h"
#include <string.h>

#define VM_FIFO_SIZE        (512)
#define VM_LINE_MAX         (220)
#define VM_LOG_LINES        (6)     /* 缓存最近几行原文供诊断 */

static uint8        s_fifo_buf[VM_FIFO_SIZE];
static fifo_struct  s_fifo;

static char         s_line[VM_LINE_MAX + 1];
static uint16       s_line_len;
static uint8        s_skip_lf;

static char         s_chars[VISION_MAP_ROWS * VISION_MAP_COLS + 1];
static uint8        s_grid[VISION_MAP_ROWS][VISION_MAP_COLS];

static volatile vision_map_state_e s_state;
static volatile uint8 s_ready;
static uint8        s_row;
static uint16       s_wait_ms;
static uint8        s_waiting;

/* 诊断 */
static volatile uint32 s_rx_bytes;
static uint32       s_tx_cmds;
static uint32       s_lines_total;
static uint32       s_lines_map_row;
static uint32       s_seen_S, s_seen_E, s_seen_M, s_seen_other;
static uint8        s_last_cmd;
static volatile uint8 s_last_rx;
static char         s_log[VM_LOG_LINES][48];
static uint8        s_log_n;
static uint8        s_log_i;

/*============================================================================
 * 工具
 *============================================================================*/
static void vm_log_line(const char *line)
{
    uint8 n = 0;
    char *dst = s_log[s_log_i];
    while (line[n] && n < 46)
    {
        dst[n] = line[n];
        n++;
    }
    dst[n] = '\0';
    s_log_i = (uint8)((s_log_i + 1) % VM_LOG_LINES);
    if (s_log_n < VM_LOG_LINES)
        s_log_n++;
}

static uint8 vm_char_to_cell(char ch)
{
    switch (ch)
    {
        case '#': return VISION_CELL_WALL;
        case '$': return VISION_CELL_BOX;
        case '.': return VISION_CELL_TARGET;
        case '*': return VISION_CELL_BOX;   /* 爆炸方块: 求解器里按箱+目标同位处理 */
        default:  return VISION_CELL_EMPTY;
    }
}

static void vm_clear_map(void)
{
    uint16 i;
    for (i = 0; i < VISION_MAP_ROWS * VISION_MAP_COLS; i++)
        s_chars[i] = '-';
    s_chars[VISION_MAP_ROWS * VISION_MAP_COLS] = '\0';
    memset(s_grid, 0, sizeof(s_grid));
    s_row = 0;
}

static void vm_store_row(uint8 row, const char *payload16)
{
    uint8 c;
    if (row >= VISION_MAP_ROWS)
        return;
    for (c = 0; c < VISION_MAP_COLS; c++)
    {
        char ch = payload16[c];
        s_chars[row * VISION_MAP_COLS + c] = ch;
        s_grid[row][c] = vm_char_to_cell(ch);
    }
}

static void vm_store_flat192(const char *payload192)
{
    uint8 r, c;
    uint16 k = 0;
    for (r = 0; r < VISION_MAP_ROWS; r++)
        for (c = 0; c < VISION_MAP_COLS; c++)
        {
            char ch = payload192[k++];
            s_chars[r * VISION_MAP_COLS + c] = ch;
            s_grid[r][c] = vm_char_to_cell(ch);
        }
    s_row = VISION_MAP_ROWS;
}

static void vm_handle_line(const char *line)
{
    uint16 len = (uint16)strlen(line);

    if (len == 0)
        return;

    s_lines_total++;
    vm_log_line(line);

    /* 无 @ 前缀容错 */
    if (line[0] != '@')
    {
        if (line[0] == 'S' && line[1] == '\0')
        {
            s_seen_S++;
            vm_clear_map();
            s_state = VISION_MAP_ST_RECV;
            s_ready = 0;
            s_wait_ms = 0;
            uart_protocol_printf("[MAP] << got S (no @)\r\n");
            return;
        }
        if (line[0] == 'E' && line[1] == '\0')
            goto handle_end;
        s_seen_other++;
        uart_protocol_printf("[MAP] << other len=%d: %.20s\r\n", (int)len, line);
        return;
    }

    /* @ACK / @BOOT — 线通心跳, 不算地图完成 (用 memcmp 防漏匹配) */
    if (len >= 4 && line[1] == 'A' && line[2] == 'C' && line[3] == 'K')
    {
        s_seen_other++;
        uart_protocol_printf("[MAP] << @ACK (link OK)\r\n");
        return;
    }
    if (len >= 5 && line[1] == 'B' && line[2] == 'O' && line[3] == 'O' && line[4] == 'T')
    {
        s_seen_other++;
        uart_protocol_printf("[MAP] << @BOOT (cam up)\r\n");
        return;
    }

    /* @S */
    if (len >= 2 && line[1] == 'S' && (len == 2 || line[2] == '\0'))
    {
        s_seen_S++;
        vm_clear_map();
        s_state = VISION_MAP_ST_RECV;
        s_ready = 0;
        s_wait_ms = 0;
        uart_protocol_printf("[MAP] << @S begin\r\n");
        return;
    }

    /* @E — 注意须在 @ERR 之前, 且 len==2 避免吃掉 ERR */
    if (len == 2 && line[1] == 'E')
    {
handle_end:
        s_seen_E++;
        s_waiting = 0;
        if (s_row == VISION_MAP_ROWS)
        {
            s_state = VISION_MAP_ST_OK;
            s_ready = 1;
            s_chars[VISION_MAP_ROWS * VISION_MAP_COLS] = '\0';
            uart_protocol_printf("[MAP] << @E OK rows=%d\r\n", (int)s_row);
        }
        else
        {
            s_state = VISION_MAP_ST_ERR;
            s_ready = 0;
            uart_protocol_printf("[MAP] << @E BAD rows=%d want=%d\r\n",
                                 (int)s_row, VISION_MAP_ROWS);
        }
        return;
    }

    /* @ERR */
    if (len >= 4 && line[1] == 'E' && line[2] == 'R' && line[3] == 'R')
    {
        s_waiting = 0;
        s_state = VISION_MAP_ST_ERR;
        s_ready = 0;
        uart_protocol_printf("[MAP] << @ERR from cam\r\n");
        return;
    }

    /* @M + 192: 仅当尚未靠 @E 成功时才置 ready, 避免确认打印两次 */
    if (len >= 2 && line[1] == 'M')
    {
        s_seen_M++;
        if ((len - 2) >= VISION_MAP_ROWS * VISION_MAP_COLS)
        {
            if (s_state == VISION_MAP_ST_OK || s_ready)
            {
                /* @E 已成功, 压缩行仅作备份日志 */
                uart_protocol_printf("[MAP] << @M ignore (already OK)\r\n");
            }
            else
            {
                vm_store_flat192(&line[2]);
                s_waiting = 0;
                s_state = VISION_MAP_ST_OK;
                s_ready = 1;
                s_chars[VISION_MAP_ROWS * VISION_MAP_COLS] = '\0';
                uart_protocol_printf("[MAP] << @M OK len=%d\r\n", (int)len);
            }
        }
        else
        {
            uart_protocol_printf("[MAP] << @M short len=%d\r\n", (int)len);
        }
        return;
    }

    /* @ + 16 地图行 */
    if (len == (1 + VISION_MAP_COLS))
    {
        /* 未见到 @S 也尝试收 (容错) */
        if (s_state == VISION_MAP_ST_IDLE || s_state == VISION_MAP_ST_WAIT)
        {
            s_state = VISION_MAP_ST_RECV;
            uart_protocol_printf("[MAP] << row before @S, force RECV\r\n");
        }
        if (s_state == VISION_MAP_ST_RECV && s_row < VISION_MAP_ROWS)
        {
            vm_store_row(s_row, &line[1]);
            s_row++;
            s_lines_map_row++;
            if (s_row == 1 || s_row == VISION_MAP_ROWS || (s_row % 4) == 0)
                uart_protocol_printf("[MAP] << row %d/12\r\n", (int)s_row);
        }
        return;
    }

    s_seen_other++;
    uart_protocol_printf("[MAP] << skip len=%d: %.24s\r\n", (int)len, line);
}

static void vm_feed_byte(uint8 byte)
{
    if (byte == '\n')
    {
        if (s_skip_lf)
        {
            s_skip_lf = 0;
            return;
        }
        s_line[s_line_len] = '\0';
        vm_handle_line(s_line);
        s_line_len = 0;
        return;
    }
    if (byte == '\r')
    {
        s_line[s_line_len] = '\0';
        vm_handle_line(s_line);
        s_line_len = 0;
        s_skip_lf = 1;
        return;
    }

    s_skip_lf = 0;
    if (s_line_len < VM_LINE_MAX)
        s_line[s_line_len++] = (char)byte;
}

static void vm_send_cmd(uint8 cmd)
{
    s_ready = 0;
    s_state = VISION_MAP_ST_WAIT;
    s_row = 0;
    s_line_len = 0;
    s_skip_lf = 0;
    s_waiting = 1;
    s_wait_ms = 0;
    s_last_cmd = cmd;
    s_tx_cmds++;

    /* 发出前清空 FIFO, 避免旧数据干扰 */
    {
        uint8 dump;
        while (fifo_used(&s_fifo) > 0)
            fifo_read_element(&s_fifo, &dump, FIFO_READ_AND_CLEAN);
    }

    uart_write_byte(VISION_MAP_UART_INDEX, cmd);

    uart_protocol_printf("[MAP] >> TX cmd=0x%02X via UART%d baud=%d\r\n",
                         (unsigned)cmd,
                         (int)VISION_MAP_UART_INDEX,
                         (int)VISION_MAP_UART_BAUD);
    uart_protocol_printf("[MAP] >> pins TX=C16 RX=C17, waiting cam...\r\n");
}

/*============================================================================
 * 公开接口
 *============================================================================*/
void vision_map_init(void)
{
    fifo_init(&s_fifo, FIFO_DATA_8BIT, s_fifo_buf, VM_FIFO_SIZE);
    s_line_len = 0;
    s_skip_lf = 0;
    s_state = VISION_MAP_ST_IDLE;
    s_ready = 0;
    s_waiting = 0;
    s_wait_ms = 0;
    s_rx_bytes = 0;
    s_tx_cmds = 0;
    s_lines_total = 0;
    s_lines_map_row = 0;
    s_seen_S = s_seen_E = s_seen_M = s_seen_other = 0;
    s_last_cmd = 0;
    s_last_rx = 0;
    s_log_n = 0;
    s_log_i = 0;
    vm_clear_map();

    uart_init(VISION_MAP_UART_INDEX, VISION_MAP_UART_BAUD,
              VISION_MAP_UART_TX_PIN, VISION_MAP_UART_RX_PIN);
    uart_rx_interrupt(VISION_MAP_UART_INDEX, ZF_ENABLE);
    interrupt_set_priority(VISION_MAP_UART_IRQN, 1);

    uart_protocol_printf("[MAP] init UART%d %d bps TX_pin/RX_pin set\r\n",
                         (int)VISION_MAP_UART_INDEX, (int)VISION_MAP_UART_BAUD);
}

void vision_map_rx_handler(void)
{
    uint8 byte;
    if (uart_query_byte(VISION_MAP_UART_INDEX, &byte))
    {
        s_rx_bytes++;
        s_last_rx = byte;
        fifo_write_buffer(&s_fifo, &byte, 1);
    }
}

void vision_map_poll(void)
{
    uint32 n = fifo_used(&s_fifo);
    uint32 i;
    uint8  byte;

    for (i = 0; i < n; i++)
    {
        if (fifo_read_element(&s_fifo, &byte, FIFO_READ_AND_CLEAN) != FIFO_SUCCESS)
            break;
        vm_feed_byte(byte);
    }
}

void vision_map_request_scan(void)
{
    vm_send_cmd(VISION_MAP_CMD_SCAN);
}

void vision_map_request_resend(void)
{
    vm_send_cmd(VISION_MAP_CMD_RESEND);
}

uint8 vision_map_is_ready(void)
{
    return s_ready ? 1 : 0;
}

vision_map_state_e vision_map_get_state(void)
{
    return s_state;
}

void vision_map_consume(void)
{
    s_ready = 0;
    if (s_state == VISION_MAP_ST_OK || s_state == VISION_MAP_ST_ERR)
        s_state = VISION_MAP_ST_IDLE;
    s_waiting = 0;
}

const char *vision_map_get_chars(void)
{
    return s_chars;
}

const uint8 (*vision_map_get_grid(void))[VISION_MAP_COLS]
{
    return (const uint8 (*)[VISION_MAP_COLS])s_grid;
}

void vision_map_print(void)
{
    uint8 r;
    uart_protocol_printf("[MAP] state=%d ready=%d rows=%d\r\n",
                         (int)s_state, (int)s_ready, (int)s_row);
    for (r = 0; r < VISION_MAP_ROWS; r++)
    {
        char line[VISION_MAP_COLS + 1];
        uint8 c;
        for (c = 0; c < VISION_MAP_COLS; c++)
            line[c] = s_chars[r * VISION_MAP_COLS + c];
        line[VISION_MAP_COLS] = '\0';
        uart_protocol_printf("%s\r\n", line);
    }
}

void vision_map_print_diag(void)
{
    uint8 k;
    const char *st =
        (s_state == VISION_MAP_ST_IDLE) ? "IDLE" :
        (s_state == VISION_MAP_ST_WAIT) ? "WAIT" :
        (s_state == VISION_MAP_ST_RECV) ? "RECV" :
        (s_state == VISION_MAP_ST_OK)   ? "OK" : "ERR";

    uart_protocol_printf("[MAP-DIAG] state=%s ready=%d waiting=%d wait_ms=%d\r\n",
                         st, (int)s_ready, (int)s_waiting, (int)s_wait_ms);
    uart_protocol_printf("[MAP-DIAG] tx_cmds=%lu last_cmd=0x%02X\r\n",
                         (unsigned long)s_tx_cmds, (unsigned)s_last_cmd);
    uart_protocol_printf("[MAP-DIAG] rx_bytes=%lu last_rx=0x%02X ('%c')\r\n",
                         (unsigned long)s_rx_bytes,
                         (unsigned)s_last_rx,
                         (s_last_rx >= 32 && s_last_rx < 127) ? (char)s_last_rx : '.');
    uart_protocol_printf("[MAP-DIAG] lines=%lu map_rows=%lu S=%lu E=%lu M=%lu other=%lu\r\n",
                         (unsigned long)s_lines_total,
                         (unsigned long)s_lines_map_row,
                         (unsigned long)s_seen_S,
                         (unsigned long)s_seen_E,
                         (unsigned long)s_seen_M,
                         (unsigned long)s_seen_other);
    uart_protocol_printf("[MAP-DIAG] cur_rows=%d fifo=%lu\r\n",
                         (int)s_row, (unsigned long)fifo_used(&s_fifo));

    if (s_log_n == 0)
    {
        uart_protocol_printf("[MAP-DIAG] no lines parsed yet\r\n");
    }
    else
    {
        uart_protocol_printf("[MAP-DIAG] last lines:\r\n");
        /* 从最旧到最新 */
        {
            uint8 start = (uint8)((s_log_i + VM_LOG_LINES - s_log_n) % VM_LOG_LINES);
            for (k = 0; k < s_log_n; k++)
            {
                uint8 idx = (uint8)((start + k) % VM_LOG_LINES);
                uart_protocol_printf("  [%d] %s\r\n", (int)k, s_log[idx]);
            }
        }
    }

    /* 判断提示 */
    if (s_tx_cmds == 0)
        uart_protocol_printf("[MAP-HINT] never TX — send 'map' first\r\n");
    else if (s_rx_bytes == 0)
        uart_protocol_printf("[MAP-HINT] TX ok but RX=0 → 线序/GND/波特率/CAM未跑?\r\n");
    else if (s_seen_S == 0 && s_lines_total == 0)
        uart_protocol_printf("[MAP-HINT] 有字节但无完整行 → 缺\\\\n 或波特率不对\r\n");
    else if (s_seen_S == 0)
        uart_protocol_printf("[MAP-HINT] 有行但无 @S → 看 last lines 格式\r\n");
    else if (s_row < VISION_MAP_ROWS)
        uart_protocol_printf("[MAP-HINT] 已 @S 但行不齐 %d/12\r\n", (int)s_row);
}

void vision_map_tick_ms(uint16 elapsed_ms)
{
    if (!s_waiting)
        return;
    s_wait_ms = (uint16)(s_wait_ms + elapsed_ms);
    if (s_wait_ms >= VISION_MAP_TIMEOUT_MS)
    {
        s_waiting = 0;
        s_state = VISION_MAP_ST_ERR;
        s_ready = 0;
        uart_protocol_printf("[MAP] timeout %dms\r\n", (int)VISION_MAP_TIMEOUT_MS);
        vision_map_print_diag();
    }
}

uint8 vision_map_wait_result(uint16 timeout_ms)
{
    uint16 t = 0;
    uint16 next_report = 500;
    uint32 rx0 = s_rx_bytes;

    uart_protocol_printf("[MAP] wait up to %dms ...\r\n", (int)timeout_ms);

    while (t < timeout_ms)
    {
        vision_map_poll();

        if (vision_map_is_ready())
        {
            uart_protocol_printf("[MAP] wait done OK at %dms rx=%lu\r\n",
                                 (int)t, (unsigned long)s_rx_bytes);
            return 1;
        }
        if (s_state == VISION_MAP_ST_ERR)
        {
            uart_protocol_printf("[MAP] wait done ERR at %dms\r\n", (int)t);
            vision_map_print_diag();
            return 0;
        }

        system_delay_ms(10);
        t = (uint16)(t + 10);
        s_wait_ms = t;

        if (t >= next_report)
        {
            uart_protocol_printf("[MAP] ..%dms st=%d rx=%lu(+%lu) rows=%d lines=%lu\r\n",
                                 (int)t,
                                 (int)s_state,
                                 (unsigned long)s_rx_bytes,
                                 (unsigned long)(s_rx_bytes - rx0),
                                 (int)s_row,
                                 (unsigned long)s_lines_total);
            next_report = (uint16)(next_report + 500);
        }
    }

    s_waiting = 0;
    s_state = VISION_MAP_ST_ERR;
    uart_protocol_printf("[MAP] wait TIMEOUT %dms\r\n", (int)timeout_ms);
    vision_map_print_diag();
    return 0;
}

uint8 vision_map_loopback_test(void)
{
    uint8 dump;
    uint8 got = 0;
    uint16 i;
    uint32 rx_before;

    uart_protocol_printf("[MAP] LOOPBACK: short C16(TX)-C17(RX), then this test\r\n");

    /* 清空 FIFO */
    while (fifo_used(&s_fifo) > 0)
        fifo_read_element(&s_fifo, &dump, FIFO_READ_AND_CLEAN);

    rx_before = s_rx_bytes;
    uart_write_byte(VISION_MAP_UART_INDEX, 0xA5);
    uart_protocol_printf("[MAP] LOOPBACK TX 0xA5 ...\r\n");

    for (i = 0; i < 50; i++)
    {
        system_delay_ms(2);
        /* 中断会进 FIFO; 也直接 query 一次兜底 */
        {
            uint8 b;
            if (uart_query_byte(VISION_MAP_UART_INDEX, &b))
            {
                s_rx_bytes++;
                s_last_rx = b;
                fifo_write_buffer(&s_fifo, &b, 1);
            }
        }
        vision_map_poll();
        if (fifo_used(&s_fifo) > 0 || s_rx_bytes > rx_before)
        {
            while (fifo_used(&s_fifo) > 0)
            {
                fifo_read_element(&s_fifo, &dump, FIFO_READ_AND_CLEAN);
                if (dump == 0xA5)
                    got = 1;
            }
            if (s_last_rx == 0xA5)
                got = 1;
            break;
        }
    }

    if (got)
        uart_protocol_printf("[MAP] LOOPBACK OK — UART1 硬件收发正常\r\n");
    else
        uart_protocol_printf("[MAP] LOOPBACK FAIL rx=%lu last=0x%02X — 检查短接/引脚\r\n",
                             (unsigned long)(s_rx_bytes - rx_before),
                             (unsigned)s_last_rx);
    return got;
}
