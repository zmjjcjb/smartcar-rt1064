/*********************************************************************************************************************
 * 文件名称          sokoban_bomb_solver
 * 功能描述          带炸弹的推箱子求解器
 *
 * 规则:
 *   - 箱子('$')推到目标('.') → 箱子和目标消失
 *   - 炸弹('*')推到墙 → 3x3范围爆炸, 炸弹和墙消失
 *   - 炸弹不能推箱子, 箱子不能推炸弹
 *   - 炸弹穿过目标点
 *   - 不能炸边界墙
 *
 * 算法: 匈牙利匹配 → 逐箱子求解 → 遇墙用炸弹炸开
 *
 * 内存: ~40KB (单箱子4000状态)
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-21        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _sokoban_bomb_solver_h_
#define _sokoban_bomb_solver_h_

#include "zf_common_headfile.h"

#define SB_BOMB_COLS            (16)
#define SB_BOMB_ROWS            (12)
#define SB_BOMB_MAX_BOXES       (5)
#define SB_BOMB_MAX_TARGETS     (5)
#define SB_BOMB_MAX_BOMBS       (2)
#define SB_BOMB_MAX_STATES      (4000)
#define SB_BOMB_HASH_SIZE       (1u << 13)
#define SB_BOMB_MAX_MOVES       (150)
#define SB_BOMB_MAX_WALK        (300)

#define SB_BOMB_DIR_UP          (0)
#define SB_BOMB_DIR_DOWN        (1)
#define SB_BOMB_DIR_LEFT        (2)
#define SB_BOMB_DIR_RIGHT       (3)

#define SB_BOMB_OK              (0)
#define SB_BOMB_ERR_FULL        (1)
#define SB_BOMB_ERR_UNSOLVABLE  (2)
#define SB_BOMB_ERR_NO_MAP      (3)
#define SB_BOMB_PARTIAL         (4)  /* 仅包含已完整送达目标的箱子动作 */

/* 移动类型 */
#define SB_BOMB_MOVE_WALK       (0)  /* 走路 */
#define SB_BOMB_MOVE_PUSH       (1)  /* 推箱子 */
#define SB_BOMB_MOVE_BOMB       (2)  /* 推炸弹 */

typedef struct
{
    uint8 move_type;    /* WALK/PUSH/BOMB */
    uint8 direction;    /* UP/DOWN/LEFT/RIGHT */
} sb_bomb_move_t;

typedef struct
{
    sb_bomb_move_t moves[SB_BOMB_MAX_WALK];
    uint16 move_count;
    uint16 push_count;  /* 推箱子次数 */
    uint16 bomb_count;  /* 推炸弹次数 */
    uint8  result_code;
} sb_bomb_solution_t;

/**
 * @brief  初始化求解器
 */
void sokoban_bomb_solver_init(void);

/**
 * @brief  加载地图 (字符串格式)
 * @param  map_str  16x12字符: '#''空格''$''.''*''@'
 * @return 0=成功
 */
uint8 sokoban_bomb_solver_load_map(const char *map_str);

/**
 * @brief  设置箱子→目标匹配
 * @param  match  长度=box数, match[i]=箱子i对应的目标索引
 */
void sokoban_bomb_solver_set_matching(const uint8 *match);

/**
 * @brief  运行求解器
 * @param  max_iterations  最大迭代次数
 * @return 求解结果
 */
const sb_bomb_solution_t* sokoban_bomb_solver_run(uint32 max_iterations);

/**
 * @brief  打印地图
 */
void sokoban_bomb_solver_print_map(void);

/**
 * @brief  打印求解结果
 */
void sokoban_bomb_solver_print_solution(const sb_bomb_solution_t *sol);

/**
 * @brief  获取求解完成后玩家位置
 */
void sokoban_bomb_solver_get_final_pos(uint8 *row, uint8 *col);

#endif /* _sokoban_bomb_solver_h_ */
