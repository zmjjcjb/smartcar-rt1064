/*********************************************************************************************************************
 * sokoban_executor.c — 求解步序列 → 底盘执行
 ********************************************************************************************************************/

#include "sokoban_executor.h"
#include "motion_control.h"
#include "uart_protocol.h"

static const char *s_dir_name[] = { "UP", "DOWN", "LEFT", "RIGHT" };

/* 等待一次 go_xy 完成 (is_done 一次性标志) */
static uint8 wait_motion_done(uint32 timeout_ms)
{
    uint32 waited = 0;
    /* 给状态机一点启动时间 */
    system_delay_ms(20);
    while (waited < timeout_ms)
    {
        if (motion_control_is_done())
            return 0;
        system_delay_ms(10);
        waited += 10;
    }
    return 1; /* 超时 */
}

/* 角度归一化到 [-180, 180] */
static float norm_deg(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/**
 * @brief  车头回正到 0° (上电朝向)
 * @note   偏差 <1° 跳过; 否则转到 +1° (加一防止振荡)
 */
static uint8 restore_heading_zero(void)
{
    float yaw = motion_control_get_yaw();
    float err = norm_deg(yaw); /* 目标 0 → err = yaw (归一化) */
    if (err < 0.0f) err = -err;

    /* 偏差 <1° → 跳过 */
    if (err < 1.0f)
    {
        uart_protocol_printf("[EXEC] heading skip yaw=%.1f (err=%.1f < 1°)\r\n",
                             (double)yaw, (double)err);
        return 0;
    }

    /* 矫正目标 = 0 + 1° */
    uart_protocol_printf("[EXEC] restore heading -> 1° (yaw=%.1f err=%.1f)\r\n",
                         (double)yaw, (double)err);

    if (motion_control_turn(1.0f) != 0)
    {
        uart_protocol_printf("[EXEC] turn(1) fail\r\n");
        return 1;
    }

    uint32 waited = 0, stable = 0;
    system_delay_ms(20);
    while (waited < SB_EXEC_HEADING_TIMEOUT_MS)
    {
        float e = norm_deg(motion_control_get_yaw() - 1.0f);
        if (e < 0.0f) e = -e;

        if (e <= SB_EXEC_HEADING_TOL_DEG)
        {
            stable += 10;
            if (stable >= SB_EXEC_HEADING_STABLE_MS)
            {
                uart_protocol_printf("[EXEC] heading OK yaw=%.1f\r\n",
                                     (double)motion_control_get_yaw());
                motion_control_stop();
                return 0;
            }
        }
        else
        {
            stable = 0;
        }
        system_delay_ms(10);
        waited += 10;
    }

    uart_protocol_printf("[EXEC] heading timeout yaw=%.1f\r\n",
                         (double)motion_control_get_yaw());
    motion_control_stop();
    return 1;
}

/* 方向 → (dx_mm, dy_mm)
 * 车头朝地图上方: +X前进 -X后退 +Y右移 -Y左移
 * (左右已与底盘 motion 层 +Y=右 对齐)
 */
static void dir_to_xy(uint8 dir, float cells, float *dx, float *dy)
{
    float dist = cells * SB_EXEC_CELL_MM;
    *dx = 0.0f;
    *dy = 0.0f;
    switch (dir)
    {
    case SB_DIR_UP:    *dx =  dist; break; /* 前进 */
    case SB_DIR_DOWN:  *dx = -dist; break; /* 后退 */
    case SB_DIR_LEFT:  *dy = -motion_control_correct_y_distance(dist); break; /* 左移 = -Y */
    case SB_DIR_RIGHT: *dy =  motion_control_correct_y_distance(dist); break; /* 右移 = +Y */
    default: break;
    }
}

uint8 sokoban_executor_build(const sb_solution_t *sol, sb_exec_plan_t *plan)
{
    uint16 i;
    if (!sol || !plan) return 1;
    plan->seg_count = 0;
    plan->result = 1;
    if ((sol->result_code != SB_OK && sol->result_code != SB_PARTIAL)
        || sol->move_count == 0)
        return 1;

    for (i = 0; i < sol->move_count; i++)
    {
        uint8 d = sol->moves[i].direction;
        uint8 p = sol->moves[i].is_push;
        if (plan->seg_count > 0)
        {
            sb_exec_seg_t *last = &plan->segs[plan->seg_count - 1];
            /* 同方向 + 同类型 → 合并 */
            if (last->direction == d && last->is_push == p && last->cells < 255)
            {
                last->cells++;
                continue;
            }
        }
        if (plan->seg_count >= SB_EXEC_MAX_SEG)
        {
            plan->result = 2;
            return 2;
        }
        plan->segs[plan->seg_count].direction = d;
        plan->segs[plan->seg_count].is_push   = p;
        plan->segs[plan->seg_count].cells     = 1;
        plan->seg_count++;
    }
    plan->result = 0;
    return 0;
}

void sokoban_executor_print_plan(const sb_exec_plan_t *plan)
{
    uint8 i;
    float total_mm = 0.0f;
    if (!plan) return;
    uart_protocol_printf("\r\n===== EXEC PLAN =====\r\n");
    uart_protocol_printf("Segs:%d  cell=%.0fmm\r\n", plan->seg_count, (double)SB_EXEC_CELL_MM);
    for (i = 0; i < plan->seg_count; i++)
    {
        const sb_exec_seg_t *s = &plan->segs[i];
        float mm = (float)s->cells * SB_EXEC_CELL_MM;
        total_mm += mm;
        uart_protocol_printf(" %2d: %s %s x%d (%.0fmm)\r\n",
                             i + 1,
                             s->is_push ? "PUSH" : "WALK",
                             s_dir_name[s->direction & 3],
                             s->cells,
                             (double)mm);
    }
    uart_protocol_printf("Total dist: %.0fmm\r\n", (double)total_mm);
    uart_protocol_printf("=====================\r\n\r\n");
}

uint8 sokoban_executor_run(const sb_exec_plan_t *plan)
{
    uint8 i;
    uint8 prev_dir = 0xFF;
    if (!plan || plan->result != 0 || plan->seg_count == 0)
        return 1;

    uart_protocol_printf("[EXEC] start segs=%d\r\n", plan->seg_count);

    /* 执行前稳定 */
    motion_control_stop();
    uart_protocol_printf("[EXEC] pre-start settle %dms\r\n", SB_EXEC_DIR_PAUSE_MS);
    system_delay_ms(SB_EXEC_DIR_PAUSE_MS);

    for (i = 0; i < plan->seg_count; i++)
    {
        const sb_exec_seg_t *s = &plan->segs[i];
        float dx, dy;
        uint8 ret;
        uint8 is_down = (s->direction == SB_DIR_DOWN);

        /* 换方向停顿 */
        if (prev_dir != 0xFF && prev_dir != s->direction)
        {
            motion_control_stop();
            uart_protocol_printf("[EXEC] dir change pause %dms\r\n", SB_EXEC_DIR_PAUSE_MS);
            system_delay_ms(SB_EXEC_DIR_PAUSE_MS);
        }

        if (is_down)
        {
            /* ---- 后退: 逐格执行, 每格 target:-180 ---- */
            uint8 cell;
            for (cell = 0; cell < s->cells; cell++)
            {
                uart_protocol_printf("[EXEC] %d/%d %s DOWN cell=%d/%d\r\n",
                                     i + 1, plan->seg_count,
                                     s->is_push ? "PUSH" : "WALK",
                                     cell + 1, s->cells);

                ret = motion_control_go_xy(-180.0f, 0);
                if (ret != 0)
                {
                    uart_protocol_printf("[EXEC] go_xy fail ret=%d\r\n", ret);
                    motion_control_stop();
                    return 1;
                }

                if (wait_motion_done(8000u) != 0)
                {
                    uart_protocol_printf("[EXEC] timeout seg %d cell %d\r\n", i + 1, cell + 1);
                    motion_control_stop();
                    return 1;
                }

                /* 里程反馈 */
                uart_protocol_printf("[EXEC]   odom: x=%.0f y=%.0f mm\r\n",
                                     (double)motion_debug_traveled_x_mm,
                                     (double)motion_debug_traveled_y_mm);

                /* 每格结束: 停稳 + 回正 */
                motion_control_stop();
                if (restore_heading_zero() != 0)
                {
                    uart_protocol_printf("[EXEC] heading fail seg %d cell %d\r\n", i + 1, cell + 1);
                    return 1;
                }
                uart_protocol_printf("[EXEC] settle pause %dms\r\n", SB_EXEC_DIR_PAUSE_MS);
                system_delay_ms(SB_EXEC_DIR_PAUSE_MS);
            }
        }
        else
        {
            /* ---- 前进/横移: 正常执行 ---- */
            dir_to_xy(s->direction, (float)s->cells, &dx, &dy);

            uart_protocol_printf("[EXEC] %d/%d %s %s cells=%d dx=%.0f dy=%.0f\r\n",
                                 i + 1, plan->seg_count,
                                 s->is_push ? "PUSH" : "WALK",
                                 s_dir_name[s->direction & 3],
                                 s->cells, (double)dx, (double)dy);

            /* 超时: 每格 3s + 5s 余量 */
            uint32 timeout_ms = (uint32)s->cells * 3000u + 5000u;

            ret = motion_control_go_xy(dx, dy);
            if (ret != 0)
            {
                uart_protocol_printf("[EXEC] go_xy fail ret=%d\r\n", ret);
                motion_control_stop();
                return 1;
            }

            if (wait_motion_done(timeout_ms) != 0)
            {
                uart_protocol_printf("[EXEC] timeout seg %d\r\n", i + 1);
                motion_control_stop();
                return 1;
            }

            /* 里程反馈 */
            uart_protocol_printf("[EXEC]   odom: x=%.0f y=%.0f mm (cmd: dx=%.0f dy=%.0f)\r\n",
                                 (double)motion_debug_traveled_x_mm,
                                 (double)motion_debug_traveled_y_mm,
                                 (double)dx, (double)dy);

            /* 停稳 + 回正 (所有方向都要) */
            motion_control_stop();
            if (restore_heading_zero() != 0)
            {
                uart_protocol_printf("[EXEC] heading fail after seg %d\r\n", i + 1);
                return 1;
            }
            uart_protocol_printf("[EXEC] settle pause %dms\r\n", SB_EXEC_DIR_PAUSE_MS);
            system_delay_ms(SB_EXEC_DIR_PAUSE_MS);
        }

        prev_dir = s->direction;
    }

    motion_control_stop();
    uart_protocol_printf("[EXEC] DONE all segs\r\n");
    return 0;
}

uint8 sokoban_executor_run_solution(const sb_solution_t *sol)
{
    sb_exec_plan_t plan;
    uint8 ret;

    ret = sokoban_executor_build(sol, &plan);
    if (ret != 0)
    {
        uart_protocol_printf("[EXEC] build fail %d\r\n", ret);
        return ret;
    }
    sokoban_executor_print_plan(&plan);
    return sokoban_executor_run(&plan);
}
