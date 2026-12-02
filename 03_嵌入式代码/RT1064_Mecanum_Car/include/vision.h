/*
 * vision.h - 双摄像头视觉系统头文件
 */
#ifndef __VISION_H__
#define __VISION_H__

#include <stdint.h>

// ============================================================
// 常量定义
// ============================================================
#define MAP_ROWS    12
#define MAP_COLS    16
#define MAX_BOXES   10

// 元素类型
#define CELL_EMPTY      0
#define CELL_WALL       1
#define CELL_BOX        2           // 黄色目标方块
#define CELL_TARGET     3           // 紫色目的地
#define CELL_BOX_ON_TARGET  4
#define CELL_PLAYER_HEAD 5          // 青色车头
#define CELL_PLAYER_TAIL 6          // 绿色车尾

// ============================================================
// 数据结构
// ============================================================

// 图案识别结果
typedef struct {
    int class_id;           // 类别编号 (0-9)
    char class_name[32];    // 类别名
    float confidence;       // 置信度
    uint8_t valid;          // 是否有效
} PatternResult;

// ============================================================
// 全局变量 (在 vision.c 中定义)
// ============================================================
extern uint8_t game_map[MAP_ROWS][MAP_COLS];
extern volatile uint8_t map_ready;
extern PatternResult pattern_results[MAX_BOXES];
extern volatile uint8_t pattern_count;

// ============================================================
// 函数声明
// ============================================================

// 初始化
void vision_init(void);

// 请求/控制
void vision_request_map(void);      // 请求摄像头1扫描地图
void vision_start_identify(void);   // 开始图案识别
void vision_stop_identify(void);    // 停止图案识别

// UART中断处理 (在UART中断回调中调用)
void vision_uart1_irq(char c);      // 摄像头1数据
void vision_uart2_irq(char c);      // 摄像头2数据

// 回调函数 (用户在main.c中重写)
void vision_on_map_ready(void);     // 地图就绪回调
void vision_on_pattern_detected(int class_id, const char* name, float conf);

// 辅助函数
uint8_t vision_get_player_head_row(void);   // 获取车头行号
uint8_t vision_get_player_head_col(void);   // 获取车头列号
uint8_t vision_get_player_tail_row(void);   // 获取车尾行号
uint8_t vision_get_player_tail_col(void);   // 获取车尾列号
uint8_t vision_find_boxes(uint8_t boxes[][2], uint8_t max_count);  // 查找所有黄色方块
uint8_t vision_find_targets(uint8_t targets[][2], uint8_t max_count);  // 查找所有紫色目的地

#endif // __VISION_H__
