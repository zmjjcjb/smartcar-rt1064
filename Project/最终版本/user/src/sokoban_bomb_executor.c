/*********************************************************************************************************************
 * sokoban_bomb_executor.c — 带炸弹的推箱子执行器
 *
 * 从 sb_bomb_solution_t 获取指令并驱动底盘
 * 顺序执行: 玩家走/推箱子/推炸弹→等1s爆炸→继续
 ********************************************************************************************************************/

#include "sokoban_bomb_executor.h"
#include "motion_control.h"
#include "imu660ra_yaw.h"
#include "uart_protocol.h"

const int8 sbe_dr[4] = { -1, 1, 0, 0 };
const int8 sbe_dc[4] = { 0, 0, -1, 1 };

static uint8  sbe_cur_r, sbe_cur_c;
static uint8  sbe_yaw_aligned = 0;

/* yaw 归一化到 [-180, 180] */
static float sbe_normalize_yaw(float yaw)
{
    while (yaw > 180.0f) yaw -= 360.0f;
    while (yaw < -180.0f) yaw += 360.0f;
    return yaw;
}

/* 目标偏航角 */
static float sbe_target_yaw(uint8 dir)
{
    switch (dir) {
    case 0: return 0.0f;    /* UP */
    case 1: return 180.0f;  /* DOWN */
    case 2: return -90.0f;  /* LEFT */
    case 3: return 90.0f;   /* RIGHT */
    default: return 0.0f;
    }
}

/* 转向: 绝对偏航角 */
static void sbe_turn(uint8 dir)
{
    float ty = sbe_target_yaw(dir);
    float cy = imu660ra_yaw_get_angle();
    float diff = sbe_normalize_yaw(ty - cy);

    if (diff > -3.0f && diff < 3.0f) {
        /* 已经朝向正确 */
        sbe_yaw_aligned = 1;
        return;
    }

    motion_control_turn(ty);

    /* 等待转向稳定: |yaw diff| < 2度 且持续 200ms */
    uint32 stable_count = 0;
    uint32 timeout = 0;
    while (timeout < 2000) {
        cy = imu660ra_yaw_get_angle();
        diff = sbe_normalize_yaw(ty - cy);

        if (diff > -2.0f && diff < 2.0f) {
            stable_count += 10;
            if (stable_count >= 200) break;
        } else {
            stable_count = 0;
        }
        system_delay_ms(10);
        timeout += 10;
    }
    sbe_yaw_aligned = 1;
}

/* 移动一格 */
static void sbe_move_one(uint8 dir)
{
    float dist = (float)SB_BOMB_EXEC_CELL_MM;
    float dx = 0.0f, dy = 0.0f;

    /* 如果转向没对齐, 先转向 */
    if (!sbe_yaw_aligned) {
        sbe_turn(dir);
    }

    /* 计算相对位移 (与sokoban_executor一致) */
    switch (dir) {
    case 0: /* UP */    dx =  dist; break;
    case 1: /* DOWN */  dx = -dist; break;
    case 2: /* LEFT */  dy = -dist; break;
    case 3: /* RIGHT */ dy =  dist; break;
    default: return;
    }

    motion_control_go_xy(dx, dy);

    /* 等待移动完成 */
    while (!motion_control_is_done()) {
        system_delay_ms(10);
    }

    /* 更新位置 */
    sbe_cur_r = (uint8)((int)sbe_cur_r + sbe_dr[dir]);
    sbe_cur_c = (uint8)((int)sbe_cur_c + sbe_dc[dir]);
}

void sokoban_bomb_executor_init(void)
{
    sbe_cur_r = 0; sbe_cur_c = 0;
    sbe_yaw_aligned = 0;
}

uint8 sokoban_bomb_executor_run(const sb_bomb_solution_t *sol,
                                 uint8 start_row, uint8 start_col)
{
    if (!sol || (sol->result_code != SB_BOMB_OK
                 && sol->result_code != SB_BOMB_PARTIAL))
        return SB_BOMB_EXEC_FAIL;

    sbe_cur_r = start_row;
    sbe_cur_c = start_col;
    sbe_yaw_aligned = 0;

    static const char *dn[] = { "UP", "DOWN", "LEFT", "RIGHT" };
    static const char *mt[] = { "WALK", "PUSH", "BOMB" };

    uart_protocol_printf("[BOMB EXEC] start (%d,%d)\r\n", sbe_cur_r + 1, sbe_cur_c + 1);

    for (uint16 i = 0; i < sol->move_count; i++) {
        uint8 dir = sol->moves[i].direction;
        uint8 mtype = sol->moves[i].move_type;

        uart_protocol_printf("[BOMB EXEC] %d/%d: %s %s (%d,%d)->(%d,%d)\r\n",
                             i + 1, sol->move_count, mt[mtype], dn[dir],
                             sbe_cur_r + 1, sbe_cur_c + 1,
                             sbe_cur_r + 1 + sbe_dr[dir], sbe_cur_c + 1 + sbe_dc[dir]);

        /* 转向 */
        sbe_yaw_aligned = 0;
        sbe_turn(dir);

        /* 移动 */
        sbe_move_one(dir);

        /* 如果是炸弹操作, 等待1秒爆炸 */
        if (mtype == SB_BOMB_MOVE_BOMB) {
            uart_protocol_printf("[BOMB EXEC] bomb! wait 1s...\r\n");
            system_delay_ms(1000);
            uart_protocol_printf("[BOMB EXEC] explosion done\r\n");
        }

        system_delay_ms(200); /* 每步间隔 */
    }

    uart_protocol_printf("[BOMB EXEC] done at (%d,%d)\r\n", sbe_cur_r + 1, sbe_cur_c + 1);
    return SB_BOMB_EXEC_OK;
}
