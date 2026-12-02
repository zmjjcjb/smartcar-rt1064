/*********************************************************************************************************************
 * 文件名称          vision_identify
 * 功能描述          右摄图案识别 UART: 发命令, 收 @X\r\n
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "vision_identify.h"
#include "uart_protocol.h"
#include <string.h>

#define VI_FIFO_SIZE    (128)
#define VI_LINE_MAX     (32)

static uint8        s_fifo_buf[VI_FIFO_SIZE];
static fifo_struct  s_fifo;

static char         s_line[VI_LINE_MAX + 1];
static uint16       s_line_len;
static uint8        s_skip_lf;

static volatile char    s_result;
static volatile uint8   s_got;
static volatile uint8   s_err;

/*============================================================================
 * 收行解析
 *============================================================================*/
static void vi_handle_line(const char *line)
{
    uint16 len = (uint16)strlen(line);

    /* @X\r\n → len==2, line[0]=='@', line[1]=结果字符 */
    if (len >= 2 && line[0] == '@')
    {
        char ch = line[1];
        /* 数字 0-9 / 字母 A-J / ? 未知 */
        if ((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'J') || ch == '?')
        {
            s_result = ch;
            s_got = 1;
            return;
        }
        /* @ACK / @OK 等心跳忽略 */
        if (ch == 'A' || ch == 'O')
            return;
    }
    /* @ERR 或其它 */
    if (len >= 4 && line[0] == '@' && line[1] == 'E')
    {
        s_err = 1;
    }
}

static void vi_feed_byte(uint8 byte)
{
    if (byte == '\n')
    {
        if (s_skip_lf) { s_skip_lf = 0; return; }
        s_line[s_line_len] = '\0';
        vi_handle_line(s_line);
        s_line_len = 0;
        return;
    }
    if (byte == '\r')
    {
        s_line[s_line_len] = '\0';
        vi_handle_line(s_line);
        s_line_len = 0;
        s_skip_lf = 1;
        return;
    }
    s_skip_lf = 0;
    if (s_line_len < VI_LINE_MAX)
        s_line[s_line_len++] = (char)byte;
}

/*============================================================================
 * 公开接口
 *============================================================================*/
void vision_identify_init(void)
{
    fifo_init(&s_fifo, FIFO_DATA_8BIT, s_fifo_buf, VI_FIFO_SIZE);
    s_line_len = 0;
    s_skip_lf = 0;
    s_result = 0;
    s_got = 0;
    s_err = 0;

    uart_init(VISION_ID_UART_INDEX, VISION_ID_UART_BAUD,
              VISION_ID_UART_TX_PIN, VISION_ID_UART_RX_PIN);
    uart_rx_interrupt(VISION_ID_UART_INDEX, ZF_ENABLE);
    interrupt_set_priority(VISION_ID_UART_IRQN, 2);

    uart_protocol_printf("[ID] init UART%d %d bps\r\n",
                         (int)VISION_ID_UART_INDEX, (int)VISION_ID_UART_BAUD);
}

void vision_identify_rx_handler(void)
{
    uint8 byte;
    if (uart_query_byte(VISION_ID_UART_INDEX, &byte))
        fifo_write_buffer(&s_fifo, &byte, 1);
}

static void vi_poll(void)
{
    uint32 n = fifo_used(&s_fifo);
    uint32 i;
    uint8  byte;
    for (i = 0; i < n; i++)
    {
        if (fifo_read_element(&s_fifo, &byte, FIFO_READ_AND_CLEAN) != FIFO_SUCCESS)
            break;
        vi_feed_byte(byte);
    }
}

void vision_identify_request(uint8 type)
{
    /* 清空旧数据 */
    uint8 dump;
    while (fifo_used(&s_fifo) > 0)
        fifo_read_element(&s_fifo, &dump, FIFO_READ_AND_CLEAN);

    s_result = 0;
    s_got = 0;
    s_err = 0;
    s_line_len = 0;
    s_skip_lf = 0;

    uart_write_byte(VISION_ID_UART_INDEX, type);
    uart_protocol_printf("[ID] >> TX 0x%02X (%s)\r\n",
                         (unsigned)type,
                         type == VISION_ID_CARTOON ? "cartoon" : "digit");
}

uint8 vision_identify_wait_result(char *result, uint16 timeout_ms)
{
    uint16 t = 0;

    while (t < timeout_ms)
    {
        vi_poll();

        if (s_got)
        {
            if (result) *result = s_result;
            uart_protocol_printf("[ID] << result='%c'\r\n", s_result);
            return 0;
        }
        if (s_err)
        {
            uart_protocol_printf("[ID] << ERR\r\n");
            return 2;
        }

        system_delay_ms(10);
        t = (uint16)(t + 10);
    }

    uart_protocol_printf("[ID] timeout %dms\r\n", (int)timeout_ms);
    return 1;
}
