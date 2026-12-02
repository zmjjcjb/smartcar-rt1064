/*********************************************************************************************************************
 * sokoban_bomb_executor.h — 带炸弹的推箱子执行器
 *
 * 从 sokoban_bomb_solution_t 获取指令并驱动底盘
 * 顺序执行: 玩家走/推箱子/推炸弹→等1s爆炸→继续
 ********************************************************************************************************************/

#ifndef SOKOBAN_BOMB_EXECUTOR_H
#define SOKOBAN_BOMB_EXECUTOR_H

#include "zf_common_headfile.h"
#include "sokoban_bomb_solver.h"

/* 错误码 */
#define SB_BOMB_EXEC_OK          (0)
#define SB_BOMB_EXEC_FAIL        (1)

/* 格长 200mm */
#define SB_BOMB_EXEC_CELL_MM    (200)

/* 初始化 */
void sokoban_bomb_executor_init(void);

/* 执行解法
 * 返回: SB_BOMB_EXEC_OK 成功
 *       SB_BOMB_EXEC_FAIL 失败
 * 阻塞调用, 执行完成后返回
 */
uint8 sokoban_bomb_executor_run(const sb_bomb_solution_t *sol,
                                 uint8 start_row, uint8 start_col);

#endif
