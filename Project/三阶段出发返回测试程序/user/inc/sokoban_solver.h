/*********************************************************************************************************************
 * 文件名称          sokoban_solver
 * 功能描述          推箱子顺序求解器 v4 — 匈牙利匹配 + 逐箱子A*
 *
 * 核心: 4箱子问题拆成4个单箱子问题, 搜索空间指数级下降
 * 规则: 箱子推到目的地 → 箱子和目的地都消失, 成为空格
 * 内存: ~60KB (单箱子5000状态), 适合MCU
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-16        Claude Code       v2: push-only A*
 * 2026-07-17        Claude Code       v3: 箱子消失+路径
 * 2026-07-17        Claude Code       v4: 顺序求解(逐箱子)
 * 2026-07-17        Claude Code       v5: 回溯跳过根节点+walk_to防下溢
 ********************************************************************************************************************/

#ifndef _sokoban_solver_h_
#define _sokoban_solver_h_

#include "zf_common_headfile.h"

#define SB_COLS             (16)
#define SB_ROWS             (12)
#define SB_MAX_BOXES        (4)
#define SB_MAX_TARGETS      (4)
#define SB_MAX_STATES       (10000)
#define SB_HASH_SIZE        (1u << 15)
#define SB_MAX_MOVES        (100)
#define SB_MAX_WALK         (200)

#define SB_DIR_UP           (0)
#define SB_DIR_DOWN         (1)
#define SB_DIR_LEFT         (2)
#define SB_DIR_RIGHT        (3)

#define SB_OK               (0)
#define SB_ERR_FULL         (1)
#define SB_ERR_UNSOLVABLE   (2)
#define SB_ERR_NO_MAP       (3)
#define SB_ERR_WALK_FAIL    (4)
#define SB_PARTIAL          (5)  /* 仅包含已完整送达目标的箱子动作 */

extern const int8 sb_dr[4];
extern const int8 sb_dc[4];

typedef struct { uint8 direction; uint8 is_push; } sb_move_t;

typedef struct
{
    sb_move_t moves[SB_MAX_WALK];
    uint16  move_count;
    uint16  push_count;
    uint32  states_explored;
    uint8   result_code;
} sb_solution_t;

void        sokoban_solver_init(void);
uint8       sokoban_solver_load_map(const char *map_str);
uint8       sokoban_solver_load_digits(const uint8 *digits);
const sb_solution_t* sokoban_solver_run(uint32 max_iterations);
void        sokoban_solver_print_map(void);
void        sokoban_solver_print_solution(const sb_solution_t *sol);

/**
 * @brief  求解完成后玩家最终位置 (run 之后有效)
 */
void        sokoban_solver_get_final_pos(uint8 *row, uint8 *col);

/**
 * @brief  设置自定义箱子→目标匹配 (solve2 用)
 * @param  match  长度=box数, match[i]=第i个箱子对应的目标索引
 *                传 NULL 恢复自动匈牙利匹配
 */
void        sokoban_solver_set_matching(const uint8 *match);

#endif
