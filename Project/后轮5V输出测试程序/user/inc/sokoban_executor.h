/*********************************************************************************************************************
 * 文件名称          sokoban_executor
 * 功能描述          将求解器步序列压缩并执行到底盘
 *
 * 规则:
 *   1. 同方向且同类(走/推)连续步合并成一段长距离 (格长 200mm)
 *   2. 换方向时停顿 0.5s
 *   3. 速度沿用 motion 默认 (与手动 D:200 相同, 不改 max_speed)
 *   4. 每次左右移动结束后: 车头回正 turn(0) → 再停 0.5s → 再继续
 *
 * 坐标系 (车头固定朝地图上方, 与 motion +Y=右 一致):
 *   UP    → +X (前进)
 *   DOWN  → -X (后退)
 *   LEFT  → -Y (左移)
 *   RIGHT → +Y (右移)
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-18        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _sokoban_executor_h_
#define _sokoban_executor_h_

#include "zf_common_headfile.h"
#include "sokoban_solver.h"

/* 一格物理长度 mm */
#define SB_EXEC_CELL_MM             (200.0f)

/* 速度: 不改动 motion 默认 (与手动 D:200 / target: 一致) */

/* 换方向停顿 ms */
#define SB_EXEC_DIR_PAUSE_MS        (500)

/* 左右移动后车头回正: 角度阈值与稳定时间 */
#define SB_EXEC_HEADING_TOL_DEG     (2.0f)
#define SB_EXEC_HEADING_STABLE_MS   (200)
#define SB_EXEC_HEADING_TIMEOUT_MS  (8000)

/* 合并后最多段数 (94 步远小于此) */
#define SB_EXEC_MAX_SEG             (80)

typedef struct
{
    uint8  direction;   /* SB_DIR_UP/DOWN/LEFT/RIGHT */
    uint8  is_push;     /* 1=推箱 0=走路 */
    uint8  cells;       /* 合并后的格数 */
} sb_exec_seg_t;

typedef struct
{
    sb_exec_seg_t segs[SB_EXEC_MAX_SEG];
    uint8  seg_count;
    uint8  result;      /* 0=OK */
} sb_exec_plan_t;

/**
 * @brief  将求解器 moves 压缩为执行段
 * @return 0=成功, 1=无解/空, 2=段数溢出
 */
uint8 sokoban_executor_build(const sb_solution_t *sol, sb_exec_plan_t *plan);

/** @brief 打印压缩后的执行计划 */
void  sokoban_executor_print_plan(const sb_exec_plan_t *plan);

/**
 * @brief  按计划依次调用 motion_control 执行
 * @note   阻塞直到全部完成; 主循环里 ISR 仍驱动底盘
 * @return 0=完成, 1=中途失败
 */
uint8 sokoban_executor_run(const sb_exec_plan_t *plan);

/**
 * @brief  求解结果直接执行 (build + print + run)
 */
uint8 sokoban_executor_run_solution(const sb_solution_t *sol);

#endif /* _sokoban_executor_h_ */
