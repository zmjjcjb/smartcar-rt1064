/*********************************************************************************************************************
 * 文件名称          sokoban
 * 功能描述          推箱子游戏核心: 地图解析 + 游戏状态 + 移动规则
 *
 * 地图格式: 16列×12行, 字符编码
 *   '#'=墙  '-'=空地  '$'=箱子  '.'=目标  '*'=箱子在目标上  '@'=玩家  '+'=玩家在目标上
 *
 * 摄像头UART格式 (数字编码):
 *   0=空地 1=墙 2=箱子 3=目标 4=箱子在目标上 5=玩家
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-16        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _sokoban_h_
#define _sokoban_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 地图常量
 *============================================================================*/
#define SOKOBAN_COLS        (16)
#define SOKOBAN_ROWS        (12)
#define SOKOBAN_MAX_BOXES   (4)     /* Level 1/2 最多4个箱子 */
#define SOKOBAN_CELLS       (SOKOBAN_COLS * SOKOBAN_ROWS)  /* 192 */

/*============================================================================
 * 地图元素编码 (内部使用)
 *============================================================================*/
#define CELL_EMPTY          (0)
#define CELL_WALL           (1)
#define CELL_TARGET         (2)
#define CELL_BOX            (3)
#define CELL_BOX_ON_TARGET  (4)
#define CELL_PLAYER         (5)
#define CELL_PLAYER_ON_TGT  (6)

/*============================================================================
 * 方向编码
 *============================================================================*/
#define DIR_UP              (0)
#define DIR_DOWN            (1)
#define DIR_LEFT            (2)
#define DIR_RIGHT           (3)
#define DIR_COUNT           (4)

/*============================================================================
 * 返回码
 *============================================================================*/
#define SOKOBAN_OK          (0)
#define SOKOBAN_ERR_FULL    (1)     /* 状态空间满 */
#define SOKOBAN_ERR_UNSOLVABLE (2)  /* 无解 */
#define SOKOBAN_ERR_TIMEOUT (3)     /* 超时 */
#define SOKOBAN_ERR_INVALID (4)     /* 参数无效 */

/*============================================================================
 * 方向增量 (row_delta, col_delta)
 *   行号增大=向下, 列号增大=向右
 *============================================================================*/
extern const int8 sokoban_dr[DIR_COUNT];
extern const int8 sokoban_dc[DIR_COUNT];

/*============================================================================
 * 游戏状态结构体
 *============================================================================*/
typedef struct
{
    uint8 grid[SOKOBAN_ROWS][SOKOBAN_COLS];  /* 当前地图 */
    uint8 player_r;                            /* 玩家行号 */
    uint8 player_c;                            /* 玩家列号 */
    uint8 num_boxes;                           /* 箱子数量 */
    uint8 num_targets;                         /* 目标数量 */
    uint8 box_pos[SOKOBAN_MAX_BOXES][2];       /* 箱子位置 [i]={row,col} */
    uint8 target_pos[SOKOBAN_MAX_BOXES][2];    /* 目标位置 [i]={row,col} */
} sokoban_state_t;

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  从字符地图初始化游戏状态
 * @param  map_str  16×12的字符地图 (每行16字符+换行, 共12行)
 * @param  state    输出: 游戏状态
 * @return 0=成功
 */
uint8 sokoban_init_from_chars(const char *map_str, sokoban_state_t *state);

/**
 * @brief  从摄像头数字编码初始化游戏状态
 * @param  digits   192个数字 (0~6), 行优先
 * @param  state    输出: 游戏状态
 * @return 0=成功
 */
uint8 sokoban_init_from_digits(const uint8 *digits, sokoban_state_t *state);

/**
 * @brief  尝试移动玩家
 * @param  state     游戏状态 (会被修改)
 * @param  direction 方向 (DIR_UP/DOWN/LEFT/RIGHT)
 * @param  is_push   输出: 是否推动了箱子
 * @return 0=成功, 1=撞墙, 2=箱子推不动
 */
uint8 sokoban_move(sokoban_state_t *state, uint8 direction, uint8 *is_push);

/**
 * @brief  检查是否全部箱子都在目标上
 */
uint8 sokoban_is_solved(const sokoban_state_t *state);

/**
 * @brief  检查某个箱子是否死锁 (在角落且不在目标上)
 */
uint8 sokoban_is_box_deadlocked(const sokoban_state_t *state, uint8 box_r, uint8 box_c);

/**
 * @brief  打印地图到串口
 */
void sokoban_print_map(const sokoban_state_t *state);

#endif /* _sokoban_h_ */
