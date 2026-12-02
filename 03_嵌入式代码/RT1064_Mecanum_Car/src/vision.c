/*
 * vision.c - 双摄像头视觉系统
 * 功能: 接收两个OpenART Mini的UART数据，融合地图和图案信息
 * 硬件: UART3 接摄像头1(地图), UART4 接摄像头2(图案)
 */
#include "vision.h"
#include <string.h>
#include <stdio.h>

// ============================================================
// 地图数据 (16x12网格)
// ============================================================
uint8_t game_map[MAP_ROWS][MAP_COLS];
volatile uint8_t map_ready = 0;

// ============================================================
// 图案识别结果
// ============================================================
PatternResult pattern_results[MAX_BOXES];
volatile uint8_t pattern_count = 0;

// ============================================================
// UART接收缓冲区
// ============================================================
static char uart1_buf[128];  // 摄像头1(地图)
static uint8_t uart1_idx = 0;

static char uart2_buf[128];  // 摄像头2(图案)
static uint8_t uart2_idx = 0;

// ============================================================
// 初始化
// ============================================================
void vision_init(void)
{
    // UART3: 摄像头1 (地图) - 115200bps
    // UART4: 摄像头2 (图案) - 115200bps
    // 在 main.c 中初始化: uart_init(UART_3, 115200); uart_init(UART_4, 115200);

    memset(game_map, 0, sizeof(game_map));
    memset(pattern_results, 0, sizeof(pattern_results));
    map_ready = 0;
    pattern_count = 0;
}

// ============================================================
// 请求地图扫描
// ============================================================
void vision_request_map(void)
{
    map_ready = 0;
    // 发送命令给摄像头1
    uart_write_string(UART_3, "SCAN\n");
}

// ============================================================
// 请求图案识别
// ============================================================
void vision_start_identify(void)
{
    pattern_count = 0;
    // 发送命令给摄像头2
    uart_write_string(UART_4, "IDENTIFY\n");
}

void vision_stop_identify(void)
{
    uart_write_string(UART_4, "STOP\n");
}

// ============================================================
// 处理摄像头1数据 (地图)
// 格式:
//   MAP_BEGIN
//   R0:0000111111000000
//   R1:0000122210000000
//   ...
//   R11:0000000000000000
//   MAP_END
// 元素编码:
//   0=空地, 1=围墙, 2=黄色方块, 3=紫色目的地, 4=方块在目的地上, 5=青色车头, 6=绿色车尾
// ============================================================
static void parse_map_line(const char* line)
{
    int row;
    if (sscanf(line, "R%d:", &row) != 1) return;
    if (row < 0 || row >= MAP_ROWS) return;

    const char* data = strchr(line, ':');
    if (!data) return;
    data++;  // 跳过':'

    for (int col = 0; col < MAP_COLS && data[col] != '\0'; col++)
    {
        game_map[row][col] = data[col] - '0';
    }
}

void vision_process_uart1(const char* data)
{
    if (strncmp(data, "MAP_BEGIN", 9) == 0)
    {
        memset(game_map, 0, sizeof(game_map));
    }
    else if (strncmp(data, "MAP_END", 7) == 0)
    {
        map_ready = 1;
        // 通知主程序地图已就绪
        vision_on_map_ready();
    }
    else if (data[0] == 'R')
    {
        parse_map_line(data);
    }
}

// ============================================================
// 处理摄像头2数据 (图案)
// 格式: PAT:类别编号,类别名,置信度
// 例如: PAT:1,pikachu,0.95
// ============================================================
static void parse_pattern_line(const char* line)
{
    if (strncmp(line, "PAT:", 4) != 0) return;

    PatternResult* p = &pattern_results[pattern_count];
    char name_buf[32];

    if (sscanf(line + 4, "%d,%[^,],%f",
               &p->class_id, name_buf, &p->confidence) == 3)
    {
        strncpy(p->class_name, name_buf, sizeof(p->class_name) - 1);
        p->valid = 1;

        if (pattern_count < MAX_BOXES - 1)
            pattern_count++;
    }
    else if (strncmp(line + 4, "none", 4) == 0)
    {
        // 没有识别到
        p->valid = 0;
    }
}

void vision_process_uart2(const char* data)
{
    parse_pattern_line(data);
}

// ============================================================
// UART中断回调 (在 main.c 的 UART 中断中调用)
// ============================================================
void vision_uart1_irq(char c)
{
    if (c == '\n' || c == '\r')
    {
        uart1_buf[uart1_idx] = '\0';
        if (uart1_idx > 0)
            vision_process_uart1(uart1_buf);
        uart1_idx = 0;
    }
    else if (uart1_idx < sizeof(uart1_buf) - 1)
    {
        uart1_buf[uart1_idx++] = c;
    }
}

void vision_uart2_irq(char c)
{
    if (c == '\n' || c == '\r')
    {
        uart2_buf[uart2_idx] = '\0';
        if (uart2_idx > 0)
            vision_process_uart2(uart2_buf);
        uart2_idx = 0;
    }
    else if (uart2_idx < sizeof(uart2_buf) - 1)
    {
        uart2_buf[uart2_idx++] = c;
    }
}

// ============================================================
// 弱定义回调, 用户在 main.c 中重写
// ============================================================
__attribute__((weak))
void vision_on_map_ready(void) {}

__attribute__((weak))
void vision_on_pattern_detected(int class_id, const char* name, float conf) {}

// ============================================================
// 辅助函数: 获取小车位置
// ============================================================
uint8_t vision_get_player_head_row(void)
{
    for (int row = 0; row < MAP_ROWS; row++)
    {
        for (int col = 0; col < MAP_COLS; col++)
        {
            if (game_map[row][col] == CELL_PLAYER_HEAD)
                return row;
        }
    }
    return 0xFF;  // 未找到
}

uint8_t vision_get_player_head_col(void)
{
    for (int row = 0; row < MAP_ROWS; row++)
    {
        for (int col = 0; col < MAP_COLS; col++)
        {
            if (game_map[row][col] == CELL_PLAYER_HEAD)
                return col;
        }
    }
    return 0xFF;
}

uint8_t vision_get_player_tail_row(void)
{
    for (int row = 0; row < MAP_ROWS; row++)
    {
        for (int col = 0; col < MAP_COLS; col++)
        {
            if (game_map[row][col] == CELL_PLAYER_TAIL)
                return row;
        }
    }
    return 0xFF;
}

uint8_t vision_get_player_tail_col(void)
{
    for (int row = 0; row < MAP_ROWS; row++)
    {
        for (int col = 0; col < MAP_COLS; col++)
        {
            if (game_map[row][col] == CELL_PLAYER_TAIL)
                return col;
        }
    }
    return 0xFF;
}

// ============================================================
// 辅助函数: 查找黄色方块和紫色目的地
// ============================================================
uint8_t vision_find_boxes(uint8_t boxes[][2], uint8_t max_count)
{
    uint8_t count = 0;
    for (int row = 0; row < MAP_ROWS && count < max_count; row++)
    {
        for (int col = 0; col < MAP_COLS && count < max_count; col++)
        {
            if (game_map[row][col] == CELL_BOX)
            {
                boxes[count][0] = row;
                boxes[count][1] = col;
                count++;
            }
        }
    }
    return count;
}

uint8_t vision_find_targets(uint8_t targets[][2], uint8_t max_count)
{
    uint8_t count = 0;
    for (int row = 0; row < MAP_ROWS && count < max_count; row++)
    {
        for (int col = 0; col < MAP_COLS && count < max_count; col++)
        {
            if (game_map[row][col] == CELL_TARGET)
            {
                targets[count][0] = row;
                targets[count][1] = col;
                count++;
            }
        }
    }
    return count;
}
