/*********************************************************************************************************************
 * 文件名称          main
 * 功能描述          麦轮底盘串口控制 + 左摄建图 + 推箱求解执行
 *
 * PC 调试串口 UART2 115200 (B18/B19):
 *   target / D / I / P / status / map / mapresend / mapshow / mapdiag / maploop
 *   idcartoon / iddigit / solve / solve2 / solve3 / solveall
 *
 * 左摄 OpenART UART1 9600 (B12/B13):
 *   MCU→CAM 0x01 SCAN / 0x02 RESEND
 *   CAM→MCU @S + 12×(@+16字符) + @E
 *
 * 右摄 OpenART UART4 9600 (C16/C17):
 *   MCU→CAM 0x01 卡通 / 0x02 数字
 *   CAM→MCU @X\r\n
 *
 * 修改记录
 * 2026-07-18  接入 vision_map: 发建图、收全图、确认打印
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "sokoban_solver.h"
#include "sokoban_executor.h"
#include "sokoban_bomb_solver.h"
#include "sokoban_bomb_executor.h"
#include "vision_map.h"
#include "vision_identify.h"

#define LED_PIN             (B9)

/* 比赛模式: 1=上电自动跑完整流程 (阶段一+二), 不等串口命令
 *           0=调试模式, 等 PC 发 solve/solve2/solveall */
#define MODE_AUTO           (0)  /* 0=调试等命令, 1=上电自动跑 (全部测完再改1) */

/* ================================================================
 * solve2 辅助函数
 * ================================================================ */

/* 方向→转向角度 (车头朝上=0°) */
static float dir_to_angle(uint8 dir
{
    switch (dir)
    {
        case SB_DIR_UP:    return   0.0f;
        case SB_DIR_DOWN:  return 180.0f;
        case SB_DIR_LEFT:  return -90.0f;
        case SB_DIR_RIGHT: return  90.0f;
        default:           return   0.0f;
    }
}

/* 等 yaw 稳定到目标角度 */
static uint8 wait_yaw_stable(float target_deg, uint16 timeout_ms)
{
    uint16 t = 0;
    uint16 stable = 0;
    while (t < timeout_ms)
    {
        float yaw = motion_control_get_yaw();
        float err = yaw - target_deg;
        if (err > 180.0f) err -= 360.0f;
        if (err < -180.0f) err += 360.0f;
        if (err < 0.0f) err = -err;

        if (err <= 3.0f)
        {
            stable += 10;
            if (stable >= 200)
            {
                motion_control_stop();
                return 0;
            }
        }
        else
            stable = 0;
        system_delay_ms(10);
        t += 10;
    }
    motion_control_stop();
    return 1;
}

/* 单格移动: 从(cur_r,cur_c)走到(tar_r,tar_c), 仅相邻格 */
static uint8 step_to(uint8 *cur_r, uint8 *cur_c, uint8 tar_r, uint8 tar_c)
{
    int dr = (int)tar_r - (int)*cur_r;
    int dc = (int)tar_c - (int)*cur_c;

    if (dr == 0 && dc == 0) return 0;

    /* 仅允许单格 */
    if ((dr != 0 && dc != 0) || (dr > 1 || dr < -1 || dc > 1 || dc < -1))
        return 1;

    float dx = (float)dr * 200.0f;
    float dy = motion_control_correct_y_distance((float)dc * 200.0f);
    uint32 w = 0;

    motion_control_go_xy(dx, dy);
    system_delay_ms(20);
    while (w < 8000)
    {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    if (w >= 8000) return 1;

    *cur_r = tar_r;
    *cur_c = tar_c;
    return 0;
}

/* 简单 BFS 走到目标格 (逐格, 不经过墙/箱) */
static uint8 walk_one_by_one(uint8 *cur_r, uint8 *cur_c,
                              uint8 dst_r, uint8 dst_c,
                              const char *map_buf)
{
    if (*cur_r == dst_r && *cur_c == dst_c) return 1;

    /* BFS 找最短路径 */
    static uint8 bfs_vis[SB_ROWS][SB_COLS];
    static uint16 bfs_parent[SB_ROWS][SB_COLS];
    uint16 queue[SB_ROWS * SB_COLS];
    uint16 qh = 0, qt = 0;

    memset(bfs_vis, 0, sizeof(bfs_vis));
    bfs_vis[*cur_r][*cur_c] = 1;
    bfs_parent[*cur_r][*cur_c] = 0xFFFF;
    queue[qt++] = (uint16)(*cur_r * SB_COLS + *cur_c);

    while (qh < qt)
    {
        uint16 pos = queue[qh++];
        uint8 r = pos / SB_COLS;
        uint8 c = pos % SB_COLS;

        if (r == dst_r && c == dst_c) break;

        for (uint8 d = 0; d < 4; d++)
        {
            int nr = (int)r + sb_dr[d];
            int nc = (int)c + sb_dc[d];
            if (nr < 0 || nr >= SB_ROWS || nc < 0 || nc >= SB_COLS) continue;
            if (bfs_vis[nr][nc]) continue;
            char ch = map_buf[nr * SB_COLS + nc];
            if (ch == '#') continue;
            bfs_vis[nr][nc] = 1;
            bfs_parent[nr][nc] = pos;
            queue[qt++] = (uint16)(nr * SB_COLS + nc);
        }
    }

    if (!bfs_vis[dst_r][dst_c]) return 0;

    /* 回溯路径 */
    uint16 path[SB_ROWS * SB_COLS];
    uint16 len = 0;
    uint16 p = (uint16)(dst_r * SB_COLS + dst_c);
    while (p != 0xFFFF && len < SB_ROWS * SB_COLS)
    {
        path[len++] = p;
        p = bfs_parent[p / SB_COLS][p % SB_COLS];
    }

    /* 逆序走 */
    for (int16 i = (int16)len - 2; i >= 0; i--)
    {
        uint8 tr = path[i] / SB_COLS;
        uint8 tc = path[i] % SB_COLS;
        if (!step_to(cur_r, cur_c, tr, tc))
        {
            uart_protocol_printf("[WALK] fail at (%d,%d)\r\n", tr, tc);
            return 0;
        }
    }
    return 1;
}

/* 找目标格旁边的可用空格 (非墙/非箱) */
static uint8 find_adjacent_empty(const char *map_buf,
                                  uint8 tr, uint8 tc,
                                  uint8 *adj_r, uint8 *adj_c,
                                  uint8 *face_dir)
{
    /* 优先顺序: 上/下/左/右 */
    static const uint8 dirs[] = { SB_DIR_UP, SB_DIR_DOWN, SB_DIR_LEFT, SB_DIR_RIGHT };
    for (uint8 i = 0; i < 4; i++)
    {
        uint8 d = dirs[i];
        int nr = (int)tr + sb_dr[d];
        int nc = (int)tc + sb_dc[d];
        if (nr < 0 || nr >= SB_ROWS || nc < 0 || nc >= SB_COLS) continue;
        char ch = map_buf[nr * SB_COLS + nc];
        if (ch != '#' && ch != '$')
        {
            *adj_r = (uint8)nr;
            *adj_c = (uint8)nc;
            /* 面对方向: 从邻格看目标 = 相反方向 */
            *face_dir = (d == SB_DIR_UP) ? SB_DIR_DOWN :
                        (d == SB_DIR_DOWN) ? SB_DIR_UP :
                        (d == SB_DIR_LEFT) ? SB_DIR_RIGHT : SB_DIR_LEFT;
            return 1;
        }
    }
    return 0;
}

/* ================================================================
 * 共用: 从发车区 (5,0) → 右1格 → 上1格 → (4,1) 到达建图位置
 * ================================================================ */
static void move_from_home_to_scan(void)
{
    float dy;
    uint32_t w;

    /* 右移 1 格 */
    dy = motion_control_correct_y_distance(200.0f);
    uart_protocol_printf("[MOVE] right 1 cell (%.0f mm)...\r\n", dy);
    motion_control_go_xy(0, dy);
    system_delay_ms(20);
    w = 0;
    while (w < 10000) {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    system_delay_ms(500);

    /* 上移 1 格 */
    uart_protocol_printf("[MOVE] up 1 cell (205 mm)...\r\n");
    motion_control_go_xy(205.0f, 0);
    system_delay_ms(20);
    w = 0;
    while (w < 10000) {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    system_delay_ms(500);

    uart_protocol_printf("[MOVE] at scan pos (4,1), settle 0.5s...\r\n");
    system_delay_ms(500);
}

/* ================================================================
 * 阶段一: 建图推箱 + 回 (6,1)
 * ================================================================ */
static uint8 do_phase1(void)
{
    #define P1_ROW  4
    #define P1_COL  1
    #define P1_HOME_R 5
    #define P1_HOME_C 0

    const char *raw_map = NULL;
    char map_buf[VISION_MAP_ROWS * VISION_MAP_COLS + 1];
    uint16 i;

    /* 从发车区移动到建图位置 */
    move_from_home_to_scan();

    uart_protocol_printf("[P1] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P1] SCAN fail\r\n");
        return 1;
    }
    raw_map = vision_map_get_chars();
    uart_protocol_printf("[P1] map OK\r\n");

    /* 打印摄像头原始地图，方便排查识别问题 */
    uart_protocol_printf("[P1] === CAM RAW MAP ===\r\n");
    vision_map_print();

    for (i = 0; i < VISION_MAP_ROWS * VISION_MAP_COLS; i++)
    {
        /* 摄像头 * = 炸弹, 普通求解器不认识, 当成空地 */
        map_buf[i] = (raw_map[i] == '*') ? '-' : raw_map[i];
    }
    map_buf[VISION_MAP_ROWS * VISION_MAP_COLS] = '\0';
    map_buf[P1_ROW * VISION_MAP_COLS + P1_COL] = '@';

    /* 打印加载给求解器的地图 (含玩家 @) */
    uart_protocol_printf("[P1] === SOLVER MAP (player at %d,%d) ===\r\n", P1_ROW, P1_COL);
    {
        uint8 rr;
        for (rr = 0; rr < VISION_MAP_ROWS; rr++)
        {
            char line[VISION_MAP_COLS + 1];
            uint8 cc;
            for (cc = 0; cc < VISION_MAP_COLS; cc++)
                line[cc] = map_buf[rr * VISION_MAP_COLS + cc];
            line[VISION_MAP_COLS] = '\0';
            uart_protocol_printf("  %s\r\n", line);
        }
    }

    /* 统计地图元素 */
    {
        uint8 nb = 0, nt = 0;
        for (i = 0; i < VISION_MAP_ROWS * VISION_MAP_COLS; i++)
        {
            if (map_buf[i] == '$') nb++;
            if (map_buf[i] == '.') nt++;
        }
        uart_protocol_printf("[P1] boxes=$=%d  targets=.=%d\r\n", nb, nt);
    }

    sokoban_solver_init();
    {
        uint8 ret = sokoban_solver_load_map(map_buf);
        uart_protocol_printf("[P1] load ret=%d\r\n", ret);
        if (ret != 0)
        {
            uart_protocol_printf("[P1] FAIL: 检查地图是否有箱子($)、目标(.)、且数量相等\r\n");
            return 1;
        }

        sokoban_solver_print_map();
        {
            const sb_solution_t *sol = sokoban_solver_run(50000);
            sokoban_solver_print_solution(sol);
            if (!sol || sol->result_code != SB_OK)
            {
                uart_protocol_printf("[P1] solver fail\r\n");
                return 1;
            }

            sb_exec_plan_t plan;
            sokoban_executor_build(sol, &plan);
            sokoban_executor_print_plan(&plan);
            uart_protocol_printf("[P1] exec...\r\n");
            ret = sokoban_executor_run(&plan);
            uart_protocol_printf("[P1] exec ret=%d\r\n", ret);
            if (ret != 0) return 1;
        }
    }

    /* 回 (5,0) — 先上下、再左右，不走斜线 */
    motion_control_stop();
    system_delay_ms(500);
    {
        uint8 end_r, end_c;
        int8 dx_cells, dy_cells;
        float dx_mm, dy_mm;
        uint32_t w;

        sokoban_solver_get_final_pos(&end_r, &end_c);
        dx_cells = (int8)end_r - (int8)P1_HOME_R;   /* +上 -下 */
        dy_cells = (int8)P1_HOME_C - (int8)end_c;    /* +右 -左 */

        uart_protocol_printf("[P1] return: end=(%d,%d) → home=(%d,%d) cells: dx=%d dy=%d\r\n",
                             end_r, end_c, P1_HOME_R, P1_HOME_C, (int)dx_cells, (int)dy_cells);

        /* 第一步: 前后移动 */
        if (dx_cells != 0)
        {
            /* 下移用 180mm/格, 上移用 200mm/格 */
            dx_mm = (dx_cells < 0) ? (float)dx_cells * 180.0f : (float)dx_cells * 200.0f;
            uart_protocol_printf("[P1] return step1: %s %.0fmm\r\n",
                                 dx_cells < 0 ? "DOWN" : "UP", (double)(dx_mm < 0 ? -dx_mm : dx_mm));
            motion_control_go_xy(dx_mm, 0);
            system_delay_ms(20); w = 0;
            while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
            motion_control_stop();
            system_delay_ms(500);
        }

        /* 第二步: 左右移动 */
        if (dy_cells != 0)
        {
            dy_mm = motion_control_correct_y_distance((float)dy_cells * 200.0f);
            uart_protocol_printf("[P1] return step2: %s %.0fmm (raw=%d cells)\r\n",
                                 dy_cells < 0 ? "LEFT" : "RIGHT",
                                 (double)(dy_mm < 0 ? -dy_mm : dy_mm),
                                 (int)(dy_cells < 0 ? -dy_cells : dy_cells));
            motion_control_go_xy(0, dy_mm);
            system_delay_ms(20); w = 0;
            while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
            motion_control_stop();
        }
        uart_protocol_printf("[P1] at (%d,%d)\r\n", P1_HOME_R, P1_HOME_C);
    }

    vision_map_consume();
    return 0;

    #undef P1_ROW
    #undef P1_COL
    #undef P1_HOME_R
    #undef P1_HOME_C
}

/* ================================================================
 * 阶段二: 识别编号 → 匹配推箱 + 回 (6,1)
 * ================================================================ */
static uint8 do_phase2(void)
{
    #define P2_HOME_R  5
    #define P2_HOME_C  0
    #define P2_START_R 4
    #define P2_START_C 1
    #define P2_ID_TIMEOUT 6000

    char  id_result;
    uint8 cur_r, cur_c;

    /* 从发车区移动到建图位置 */
    move_from_home_to_scan();

    uart_protocol_printf("[P2] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P2] SCAN fail\r\n");
        return 1;
    }

    {
        const char *raw = vision_map_get_chars();
        char map_buf[VISION_MAP_ROWS * VISION_MAP_COLS + 1];
        uint16 i;
        uint8  nb = 0, nt = 0;
        uint8  box_r[SB_MAX_BOXES], box_c[SB_MAX_BOXES];
        uint8  tgt_r[SB_MAX_TARGETS], tgt_c[SB_MAX_TARGETS];
        uint8  box_id[SB_MAX_BOXES], tgt_id[SB_MAX_TARGETS];
        uint8  match[SB_MAX_BOXES];
        uint8  adj_r, adj_c, face_dir;
        float  face_angle;

        for (i = 0; i < SB_MAX_BOXES; i++)  box_id[i] = 0xFF;
        for (i = 0; i < SB_MAX_TARGETS; i++) tgt_id[i] = 0xFF;

        for (i = 0; i < VISION_MAP_ROWS * VISION_MAP_COLS; i++)
        {
            if (raw[i] == '$' && nb < SB_MAX_BOXES)
            { box_r[nb] = (uint8)(i / 16); box_c[nb] = (uint8)(i % 16); nb++; }
            if (raw[i] == '.' && nt < SB_MAX_TARGETS)
            { tgt_r[nt] = (uint8)(i / 16); tgt_c[nt] = (uint8)(i % 16); nt++; }
        }
        if (nb == 0 || nb != nt)
        {
            uart_protocol_printf("[P2] box=%d tgt=%d bad\r\n", nb, nt);
            return 1;
        }
        uart_protocol_printf("[P2] %d boxes, %d targets\r\n", nb, nt);

        for (i = 0; i < VISION_MAP_ROWS * VISION_MAP_COLS; i++)
            map_buf[i] = raw[i];
        map_buf[VISION_MAP_ROWS * VISION_MAP_COLS] = '\0';

        cur_r = P2_START_R;
        cur_c = P2_START_C;

        /* 识别箱子 (卡通) */
        for (i = 0; i < nb; i++)
        {
            uart_protocol_printf("[P2] box[%d]=(%d,%d)\r\n", i, box_r[i], box_c[i]);
            if (!find_adjacent_empty(map_buf, box_r[i], box_c[i], &adj_r, &adj_c, &face_dir))
            { uart_protocol_printf("[P2] no adj!\r\n"); continue; }

            if (!walk_one_by_one(&cur_r, &cur_c, adj_r, adj_c, map_buf))
            { uart_protocol_printf("[P2] walk fail\r\n"); continue; }

            face_angle = dir_to_angle(face_dir);
            motion_control_turn(face_angle);
            wait_yaw_stable(face_angle, 4000);

            vision_identify_request(VISION_ID_CARTOON);
            if (vision_identify_wait_result(&id_result, P2_ID_TIMEOUT) == 0
                && id_result >= 'A' && id_result <= 'J')
            {
                box_id[i] = (uint8)(id_result - 'A');
                uart_protocol_printf("[P2] box[%d]='%c' id=%d\r\n", i, id_result, box_id[i]);
            }
            else
                uart_protocol_printf("[P2] box[%d] id fail\r\n", i);

            motion_control_turn(0.0f);
            wait_yaw_stable(0.0f, 4000);
            system_delay_ms(300);
        }

        /* 识别目标 (数字) */
        for (i = 0; i < nt; i++)
        {
            uart_protocol_printf("[P2] tgt[%d]=(%d,%d)\r\n", i, tgt_r[i], tgt_c[i]);
            if (!find_adjacent_empty(map_buf, tgt_r[i], tgt_c[i], &adj_r, &adj_c, &face_dir))
            { uart_protocol_printf("[P2] no adj!\r\n"); continue; }

            if (!walk_one_by_one(&cur_r, &cur_c, adj_r, adj_c, map_buf))
            { uart_protocol_printf("[P2] walk fail\r\n"); continue; }

            face_angle = dir_to_angle(face_dir);
            motion_control_turn(face_angle);
            wait_yaw_stable(face_angle, 4000);

            vision_identify_request(VISION_ID_DIGIT);
            if (vision_identify_wait_result(&id_result, P2_ID_TIMEOUT) == 0
                && id_result >= '0' && id_result <= '9')
            {
                tgt_id[i] = (uint8)(id_result - '0');
                uart_protocol_printf("[P2] tgt[%d]='%c' id=%d\r\n", i, id_result, tgt_id[i]);
            }
            else
                uart_protocol_printf("[P2] tgt[%d] id fail\r\n", i);

            motion_control_turn(0.0f);
            wait_yaw_stable(0.0f, 4000);
            system_delay_ms(300);
        }

        /* 匹配 */
        {
            uint8 bi, ti;
            for (bi = 0; bi < nb; bi++)
            {
                match[bi] = 0xFF;
                if (box_id[bi] == 0xFF) continue;
                for (ti = 0; ti < nt; ti++)
                {
                    if (tgt_id[ti] == box_id[bi])
                    {
                        match[bi] = ti;
                        uart_protocol_printf("[P2] match: box[%d]('%c')->tgt[%d]('%c')\r\n",
                                             bi, 'A'+box_id[bi], ti, '0'+tgt_id[ti]);
                        break;
                    }
                }
                if (match[bi] == 0xFF)
                    uart_protocol_printf("[P2] box[%d] no match\r\n", bi);
            }
        }

        /* 回出发点求解 */
        walk_one_by_one(&cur_r, &cur_c, P2_START_R, P2_START_C, map_buf);
        motion_control_turn(0.0f);
        wait_yaw_stable(0.0f, 3000);

        map_buf[P2_START_R * VISION_MAP_COLS + P2_START_C] = '@';

        sokoban_solver_init();
        sokoban_solver_set_matching(match);
        {
            uint8 ret = sokoban_solver_load_map(map_buf);
            uart_protocol_printf("[P2] load ret=%d\r\n", ret);
            if (ret != 0) return 1;

            sokoban_solver_print_map();
            {
                const sb_solution_t *sol = sokoban_solver_run(50000);
                sokoban_solver_print_solution(sol);
                if (!sol || sol->result_code != SB_OK)
                {
                    uart_protocol_printf("[P2] solver fail\r\n");
                    return 1;
                }

                sb_exec_plan_t plan;
                sokoban_executor_build(sol, &plan);
                sokoban_executor_print_plan(&plan);
                uart_protocol_printf("[P2] exec...\r\n");
                ret = sokoban_executor_run(&plan);
                uart_protocol_printf("[P2] exec ret=%d\r\n", ret);
                if (ret != 0) return 1;
            }
        }

        /* 回 (5,0) — 先上下、再左右，不走斜线 */
        motion_control_stop();
        system_delay_ms(500);
        {
            uint8 end_r, end_c;
            int8 dx_cells, dy_cells;
            float dx_mm, dy_mm;
            uint32_t w;

            sokoban_solver_get_final_pos(&end_r, &end_c);
            dx_cells = (int8)end_r - (int8)P2_HOME_R;
            dy_cells = (int8)P2_HOME_C - (int8)end_c;

            uart_protocol_printf("[P2] return: end=(%d,%d) → home=(%d,%d) cells: dx=%d dy=%d\r\n",
                                 end_r, end_c, P2_HOME_R, P2_HOME_C, (int)dx_cells, (int)dy_cells);

            if (dx_cells != 0)
            {
                dx_mm = (dx_cells < 0) ? (float)dx_cells * 180.0f : (float)dx_cells * 200.0f;
                uart_protocol_printf("[P2] return step1: %s %.0fmm\r\n",
                                     dx_cells < 0 ? "DOWN" : "UP",
                                     (double)(dx_mm < 0 ? -dx_mm : dx_mm));
                motion_control_go_xy(dx_mm, 0);
                system_delay_ms(20); w = 0;
                while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
                motion_control_stop();
                system_delay_ms(500);
            }

            if (dy_cells != 0)
            {
                dy_mm = motion_control_correct_y_distance((float)dy_cells * 200.0f);
                uart_protocol_printf("[P2] return step2: %s %.0fmm\r\n",
                                     dy_cells < 0 ? "LEFT" : "RIGHT",
                                     (double)(dy_mm < 0 ? -dy_mm : dy_mm));
                motion_control_go_xy(0, dy_mm);
                system_delay_ms(20); w = 0;
                while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
                motion_control_stop();
            }
            uart_protocol_printf("[P2] at (%d,%d) done\r\n", P2_HOME_R, P2_HOME_C);
        }
    }

    vision_map_consume();
    return 0;

    #undef P2_HOME_R
    #undef P2_HOME_C
    #undef P2_START_R
    #undef P2_START_C
    #undef P2_ID_TIMEOUT
}

/* ================================================================
 * 阶段三: 识别编号 + 炸弹 → 匹配推箱 + 回 (6,1)
 * ================================================================ */
static uint8 do_phase3(void)
{
    #define P3_HOME_R  5
    #define P3_HOME_C  0
    #define P3_START_R 4
    #define P3_START_C 1
    #define P3_ID_TIMEOUT 6000

    char  id_result;
    uint8 cur_r, cur_c;

    /* 从发车区移动到建图位置 */
    move_from_home_to_scan();

    uart_protocol_printf("[P3] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P3] SCAN fail\r\n");
        return 1;
    }

    {
        const char *raw = vision_map_get_chars();
        char map_buf[SB_BOMB_ROWS * SB_BOMB_COLS + 1];
        uint16 i;
        uint8  nb = 0, nt = 0, nbo = 0;
        uint8  box_overflow = 0, tgt_overflow = 0;
        uint8  box_r[SB_BOMB_MAX_BOXES], box_c[SB_BOMB_MAX_BOXES];
        uint8  tgt_r[SB_BOMB_MAX_TARGETS], tgt_c[SB_BOMB_MAX_TARGETS];
        uint8  box_id[SB_BOMB_MAX_BOXES], tgt_id[SB_BOMB_MAX_TARGETS];
        uint8  match[SB_BOMB_MAX_BOXES];
        uint8  adj_r, adj_c, face_dir;
        float  face_angle;

        for (i = 0; i < SB_BOMB_MAX_BOXES; i++)  box_id[i] = 0xFF;
        for (i = 0; i < SB_BOMB_MAX_TARGETS; i++) tgt_id[i] = 0xFF;

        /* 第三关固定为 5 个箱子、5 个目标、1 个炸弹。炸弹由左摄直接发 '*'。 */
        for (i = 0; i < SB_BOMB_ROWS * SB_BOMB_COLS; i++)
        {
            if (raw[i] == '$')
            {
                if (nb < SB_BOMB_MAX_BOXES)
                {
                    box_r[nb] = (uint8)(i / SB_BOMB_COLS);
                    box_c[nb] = (uint8)(i % SB_BOMB_COLS);
                    nb++;
                }
                else
                {
                    box_overflow = 1;
                }
            }
            else if (raw[i] == '.')
            {
                if (nt < SB_BOMB_MAX_TARGETS)
                {
                    tgt_r[nt] = (uint8)(i / SB_BOMB_COLS);
                    tgt_c[nt] = (uint8)(i % SB_BOMB_COLS);
                    nt++;
                }
                else
                {
                    tgt_overflow = 1;
                }
            }
            else if (raw[i] == '*')
            {
                nbo++;
            }
        }
        if (box_overflow || tgt_overflow
            || nb != SB_BOMB_MAX_BOXES
            || nt != SB_BOMB_MAX_TARGETS
            || nbo != 1)
        {
            uart_protocol_printf("[P3] map bad: box=%d tgt=%d bomb=%d ovf=%d/%d (need 5/5/1)\r\n",
                                 nb, nt, nbo, box_overflow, tgt_overflow);
            return 1;
        }
        uart_protocol_printf("[P3] map OK: %d boxes, %d targets, %d bomb\r\n", nb, nt, nbo);

        for (i = 0; i < SB_BOMB_ROWS * SB_BOMB_COLS; i++)
            map_buf[i] = raw[i];
        map_buf[SB_BOMB_ROWS * SB_BOMB_COLS] = '\0';

        cur_r = P3_START_R;
        cur_c = P3_START_C;

        /* 识别箱子 (卡通) */
        for (i = 0; i < nb; i++)
        {
            uart_protocol_printf("[P3] box[%d]=(%d,%d)\r\n", i, box_r[i], box_c[i]);
            if (!find_adjacent_empty(map_buf, box_r[i], box_c[i], &adj_r, &adj_c, &face_dir))
            { uart_protocol_printf("[P3] no adj!\r\n"); continue; }

            if (!walk_one_by_one(&cur_r, &cur_c, adj_r, adj_c, map_buf))
            { uart_protocol_printf("[P3] walk fail\r\n"); continue; }

            face_angle = dir_to_angle(face_dir);
            motion_control_turn(face_angle);
            wait_yaw_stable(face_angle, 4000);

            vision_identify_request(VISION_ID_CARTOON);
            if (vision_identify_wait_result(&id_result, P3_ID_TIMEOUT) == 0
                && id_result >= 'A' && id_result <= 'J')
            {
                box_id[i] = (uint8)(id_result - 'A');
                uart_protocol_printf("[P3] box[%d]='%c' id=%d\r\n", i, id_result, box_id[i]);
            }
            else
                uart_protocol_printf("[P3] box[%d] id fail\r\n", i);

            motion_control_turn(0.0f);
            wait_yaw_stable(0.0f, 4000);
            system_delay_ms(300);
        }

        /* 识别目标 (数字) */
        for (i = 0; i < nt; i++)
        {
            uart_protocol_printf("[P3] tgt[%d]=(%d,%d)\r\n", i, tgt_r[i], tgt_c[i]);
            if (!find_adjacent_empty(map_buf, tgt_r[i], tgt_c[i], &adj_r, &adj_c, &face_dir))
            { uart_protocol_printf("[P3] no adj!\r\n"); continue; }

            if (!walk_one_by_one(&cur_r, &cur_c, adj_r, adj_c, map_buf))
            { uart_protocol_printf("[P3] walk fail\r\n"); continue; }

            face_angle = dir_to_angle(face_dir);
            motion_control_turn(face_angle);
            wait_yaw_stable(face_angle, 4000);

            vision_identify_request(VISION_ID_DIGIT);
            if (vision_identify_wait_result(&id_result, P3_ID_TIMEOUT) == 0
                && id_result >= '0' && id_result <= '9')
            {
                tgt_id[i] = (uint8)(id_result - '0');
                uart_protocol_printf("[P3] tgt[%d]='%c' id=%d\r\n", i, id_result, tgt_id[i]);
            }
            else
            {
                /* 保留 unknown，继续识别剩余目标；全部结束后统一检查。 */
                uart_protocol_printf("[P3] tgt[%d] digit id fail, continue\r\n", i);
            }

            motion_control_turn(0.0f);
            wait_yaw_stable(0.0f, 4000);
            system_delay_ms(300);
        }

        /* 全部识别完成后再汇总和匹配，单点失败不影响后续识别。 */
        {
            uint8 bi, ti;
            uint8 unknown_box = 0, unknown_tgt = 0, unmatched = 0;

            uart_protocol_printf("[P3] === ID SUMMARY ===\r\n");
            for (bi = 0; bi < nb; bi++)
            {
                if (box_id[bi] == 0xFF)
                {
                    unknown_box++;
                    uart_protocol_printf("[P3] box[%d](%d,%d)=UNKNOWN\r\n",
                                         bi, box_r[bi], box_c[bi]);
                }
                else
                {
                    uart_protocol_printf("[P3] box[%d](%d,%d)='%c'\r\n",
                                         bi, box_r[bi], box_c[bi], 'A' + box_id[bi]);
                }
            }
            for (ti = 0; ti < nt; ti++)
            {
                if (tgt_id[ti] == 0xFF)
                {
                    unknown_tgt++;
                    uart_protocol_printf("[P3] tgt[%d](%d,%d)=UNKNOWN\r\n",
                                         ti, tgt_r[ti], tgt_c[ti]);
                }
                else
                {
                    uart_protocol_printf("[P3] tgt[%d](%d,%d)='%c'\r\n",
                                         ti, tgt_r[ti], tgt_c[ti], '0' + tgt_id[ti]);
                }
            }

            for (bi = 0; bi < nb; bi++)
            {
                match[bi] = 0xFF;
                if (box_id[bi] == 0xFF) continue;
                for (ti = 0; ti < nt; ti++)
                {
                    if (tgt_id[ti] == 0xFF) continue;
                    if (tgt_id[ti] == box_id[bi])
                    {
                        match[bi] = ti;
                        uart_protocol_printf("[P3] match: box[%d]('%c')->tgt[%d]('%c')\r\n",
                                             bi, 'A'+box_id[bi], ti, '0'+tgt_id[ti]);
                        break;
                    }
                }
                if (match[bi] == 0xFF)
                {
                    unmatched++;
                    uart_protocol_printf("[P3] box[%d] no match\r\n", bi);
                }
            }

            uart_protocol_printf("[P3] ID result: unknown_box=%d unknown_tgt=%d unmatched=%d\r\n",
                                 unknown_box, unknown_tgt, unmatched);
            if (unknown_box || unknown_tgt || unmatched)
            {
                uart_protocol_printf("[P3] ID incomplete, skip solve/exec\r\n");
                return 1;
            }
        }

        /* 回出发点求解 */
        walk_one_by_one(&cur_r, &cur_c, P3_START_R, P3_START_C, map_buf);
        motion_control_turn(0.0f);
        wait_yaw_stable(0.0f, 3000);

        map_buf[P3_START_R * SB_BOMB_COLS + P3_START_C] = '@';

        /* 使用炸弹求解器 */
        sokoban_bomb_solver_init();
        sokoban_bomb_solver_set_matching(match);
        {
            uint8 ret = sokoban_bomb_solver_load_map(map_buf);
            uart_protocol_printf("[P3] load ret=%d\r\n", ret);
            if (ret != 0) return 1;

            sokoban_bomb_solver_print_map();
            {
                const sb_bomb_solution_t *sol = sokoban_bomb_solver_run(50000);
                sokoban_bomb_solver_print_solution(sol);
                if (!sol || sol->result_code != SB_BOMB_OK)
                {
                    uart_protocol_printf("[P3] solver fail\r\n");
                    return 1;
                }

                /* 执行 */
                sokoban_bomb_executor_init();
                ret = sokoban_bomb_executor_run(sol, P3_START_R, P3_START_C);
                uart_protocol_printf("[P3] exec ret=%d\r\n", ret);
                if (ret != SB_BOMB_EXEC_OK) return 1;
            }
        }

        /* 回 (5,0) — 先上下、再左右，不走斜线 */
        motion_control_stop();
        system_delay_ms(500);
        {
            uint8 end_r, end_c;
            int8 dx_cells, dy_cells;
            float dx_mm, dy_mm;
            uint32_t w;

            sokoban_bomb_solver_get_final_pos(&end_r, &end_c);
            dx_cells = (int8)end_r - (int8)P3_HOME_R;
            dy_cells = (int8)P3_HOME_C - (int8)end_c;

            uart_protocol_printf("[P3] return: end=(%d,%d) → home=(%d,%d) cells: dx=%d dy=%d\r\n",
                                 end_r, end_c, P3_HOME_R, P3_HOME_C, (int)dx_cells, (int)dy_cells);

            if (dx_cells != 0)
            {
                dx_mm = (dx_cells < 0) ? (float)dx_cells * 180.0f : (float)dx_cells * 200.0f;
                uart_protocol_printf("[P3] return step1: %s %.0fmm\r\n",
                                     dx_cells < 0 ? "DOWN" : "UP",
                                     (double)(dx_mm < 0 ? -dx_mm : dx_mm));
                motion_control_go_xy(dx_mm, 0);
                system_delay_ms(20); w = 0;
                while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
                motion_control_stop();
                system_delay_ms(500);
            }

            if (dy_cells != 0)
            {
                dy_mm = motion_control_correct_y_distance((float)dy_cells * 200.0f);
                uart_protocol_printf("[P3] return step2: %s %.0fmm\r\n",
                                     dy_cells < 0 ? "LEFT" : "RIGHT",
                                     (double)(dy_mm < 0 ? -dy_mm : dy_mm));
                motion_control_go_xy(0, dy_mm);
                system_delay_ms(20); w = 0;
                while (w < 15000) { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
                motion_control_stop();
            }
            uart_protocol_printf("[P3] at (%d,%d) done\r\n", P3_HOME_R, P3_HOME_C);
        }
    }

    vision_map_consume();
    return 0;

    #undef P3_HOME_R
    #undef P3_HOME_C
    #undef P3_START_R
    #undef P3_START_C
    #undef P3_ID_TIMEOUT
}

/* 依次执行阶段一和阶段二 */
static void do_solve_all(void)
{
    uint8 ret;
    uint32_t w;

    uart_protocol_printf("[ALL] === phase1 start ===\r\n");
    ret = do_phase1();
    uart_protocol_printf("[ALL] phase1 ret=%d\r\n", ret);

    uart_protocol_printf("[ALL] pause 1s\r\n");
    system_delay_ms(1000);

    /* 从 (6,1) 移到 (6,3): +Y 右移 2 格 */
    uart_protocol_printf("[ALL] (6,1)->(6,3)\r\n");
    {
        float dy = motion_control_correct_y_distance(400.0f);
        w = 0;
        motion_control_go_xy(0.0f, dy);
        system_delay_ms(20);
        while (w < 10000)
        {
            if (motion_control_is_done()) break;
            system_delay_ms(10);
            w += 10;
        }
        motion_control_stop();
        uart_protocol_printf("[ALL] at (6,3) w=%lu\r\n", (unsigned long)w);
    }

    uart_protocol_printf("[ALL] === phase2 start ===\r\n");
    ret = do_phase2();
    uart_protocol_printf("[ALL] phase2 ret=%d\r\n", ret);
    uart_protocol_printf("[ALL] === done ===\r\n");
}

int main(void)
{
    int16_t tar_x = 0;
    int16_t tar_y = 0;
    float Clock = 0;
    float tar_angle = 0;

    /* ---- 时钟 ---- */
    clock_init(SYSTEM_CLOCK_600M);

    /* ---- LED / 按键 ---- */
    gpio_init(LED_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    key_init(10);
    for (uint8 i = 0; i < 3; i++)
    {
        gpio_set_level(LED_PIN, GPIO_HIGH);
        system_delay_ms(150);
        gpio_set_level(LED_PIN, GPIO_LOW);
        system_delay_ms(150);
    }

    /* ---- PC 调试串口 115200 ---- */
    uart_protocol_init();

    /* ---- 左摄地图 UART1 9600 (B12/B13) ---- */
    vision_map_init();

    /* ---- 右摄识别 UART4 9600 (C16/C17) ---- */
    vision_identify_init();

    uart_protocol_printf("[MAIN] vision UART1(map) UART4(id) ready\r\n");
    uart_protocol_printf("[MAIN] PC cmd: map / solve / solve2 / solveall / status\r\n");

    /* ---- DRV8701E 电源稳定 ---- */
    system_delay_ms(300);

    /* 运动控制 (含 PID / IMU) */
    uint8 imu_warn = motion_control_init();

    /* ---- 全局中断 ---- */
    interrupt_global_enable(0);

    pid_enabled = true;

    if (imu_warn & 1)
    {
        uart_protocol_printf("[MAIN] !! IMU FAILED (warn=0x%02X) !!\r\n", imu_warn);
        for (uint8 i = 0; i < 5; i++)
        {
            gpio_set_level(LED_PIN, GPIO_HIGH);
            system_delay_ms(100);
            gpio_set_level(LED_PIN, GPIO_LOW);
            system_delay_ms(100);
        }
    }
    else
    {
        uart_protocol_printf("[MAIN] IMU OK\r\n");
        gpio_set_level(LED_PIN, GPIO_HIGH);
        system_delay_ms(1000);
        gpio_set_level(LED_PIN, GPIO_LOW);
    }

    {
        uint8 ret = motion_control_turn(0);
        uart_protocol_printf("[MAIN] turn(0) ret=%d\r\n", ret);
    }

    /* ================================================================
 * MODE_AUTO: 上电自动执行完整比赛流程
 * ================================================================ */
#if MODE_AUTO
    {
        uint8 ret;

        uart_protocol_printf("[AUTO] === start ===\r\n");

        /* 阶段一: 匈牙利匹配推箱 */
        uart_protocol_printf("[AUTO] phase1...\r\n");
        ret = do_phase1();
        uart_protocol_printf("[AUTO] phase1 ret=%d\r\n", ret);

        /* 等 1s */
        system_delay_ms(1000);

        /* 从 (6,1) 走到 (6,3): 列1→3 = +Y 400mm */
        uart_protocol_printf("[AUTO] (6,1)->(6,3)\r\n");
        {
            uint32_t w = 0;
            motion_control_go_xy(0.0f, motion_control_correct_y_distance(400.0f));
            system_delay_ms(20);
            while (w < 10000)
            { if (motion_control_is_done()) break; system_delay_ms(10); w += 10; }
            motion_control_stop();
        }

        /* 阶段二: 识别编号匹配推箱 */
        uart_protocol_printf("[AUTO] phase2...\r\n");
        ret = do_phase2();
        uart_protocol_printf("[AUTO] phase2 ret=%d\r\n", ret);

        uart_protocol_printf("[AUTO] === done ===\r\n");
    }
#endif

    /* **************************** 主循环 (串口监控 / 调试覆盖) **************************** */
    while (1)
    {
        /* PC 串口 + 左摄串口 */
        uart_protocol_poll();
        vision_map_poll();
        key_scanner();

        /* KEY1=solve, KEY2=solve2, KEY3=solve3, KEY4=solveall */
        if (key_get_state(KEY_1) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_1);
            uart_protocol_printf("[KEY1] solve\r\n");
            do_phase1();
        }
        else if (key_get_state(KEY_2) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_2);
            uart_protocol_printf("[KEY2] solve2\r\n");
            do_phase2();
        }
        else if (key_get_state(KEY_3) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_3);
            uart_protocol_printf("[KEY3] solve3\r\n");
            do_phase3();
        }
        else if (key_get_state(KEY_4) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_4);
            uart_protocol_printf("[KEY4] solveall\r\n");
            do_solve_all();
        }

        /* PC 指令 */
        const uart_protocol_data_t *data = uart_protocol_get_data();
        if (data->new_data)
        {
            if (strcmp((const char *)data->prefix, "target") == 0 && data->channel_count >= 1)
            {
                tar_x = (int16_t)data->channels[0];
                uint8 ret = motion_control_go_xy(tar_x, 0);
                uart_protocol_printf("[CMD] go_xy(%d,0) ret=%d\r\n", tar_x, ret);
            }
            else if (strcmp((const char *)data->prefix, "P") == 0 && data->channel_count >= 1)
            {
                Clock = data->channels[0];
                uint8 ret = motion_turn_around((uint8)Clock);
                uart_protocol_printf("[CMD] turn_around(%d) ret=%d\r\n", (int)Clock, ret);
            }
            else if (strcmp((const char *)data->prefix, "I") == 0 && data->channel_count >= 1)
            {
                tar_angle = data->channels[0];
                uint8 ret = motion_control_turn(tar_angle);
                uart_protocol_printf("[CMD] turn(%.1f) ret=%d\r\n", tar_angle, ret);
            }
            else if (strcmp((const char *)data->prefix, "D") == 0 && data->channel_count >= 1)
            {
                tar_y = (int16_t)data->channels[0];
                float corrected_y = motion_control_correct_y_distance((float)tar_y);
                uint8 ret = motion_control_go_xy(0, corrected_y);
                uart_protocol_printf("[CMD] go_xy(0,%.0f) ret=%d\r\n", corrected_y, ret);
            }
            else if (strcmp((const char *)data->prefix, "status") == 0)
            {
                uart_protocol_printf("[STATUS] IMU=%s state=%d\r\n",
                    motion_control_imu_available() ? "OK" : "FAIL",
                    motion_control_get_state());
                uart_protocol_printf("[STATUS] yaw=%.1f map_st=%d ready=%d\r\n",
                    motion_control_get_yaw(),
                    (int)vision_map_get_state(),
                    (int)vision_map_is_ready());
                vision_map_print_diag();
            }
            else if (strcmp((const char *)data->prefix, "map") == 0)
            {
                /* 发 SCAN 并阻塞等待, 过程中每 0.5s 打进度 */
                uart_protocol_printf("[MAP] === SCAN start ===\r\n");
                vision_map_request_scan();
                if (vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
                {
                    uart_protocol_printf("[MAP] OK confirmed, 12x16 received\r\n");
                    vision_map_print();
                    vision_map_consume();
                }
                else
                {
                    uart_protocol_printf("[MAP] FAIL — 见上方 DIAG/HINT\r\n");
                    vision_map_consume();
                }
            }
            else if (strcmp((const char *)data->prefix, "mapresend") == 0)
            {
                uart_protocol_printf("[MAP] === RESEND start ===\r\n");
                vision_map_request_resend();
                if (vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
                {
                    uart_protocol_printf("[MAP] OK resent\r\n");
                    vision_map_print();
                    vision_map_consume();
                }
                else
                {
                    uart_protocol_printf("[MAP] RESEND FAIL\r\n");
                    vision_map_consume();
                }
            }
            else if (strcmp((const char *)data->prefix, "mapshow") == 0)
            {
                vision_map_print();
            }
            else if (strcmp((const char *)data->prefix, "mapdiag") == 0)
            {
                vision_map_print_diag();
            }
            else if (strcmp((const char *)data->prefix, "maploop") == 0)
            {
                /* 硬件环回: 先把 C16 与 C17 短接, 再发此命令 */
                vision_map_loopback_test();
            }
            else if (strcmp((const char *)data->prefix, "idcartoon") == 0)
            {
                /* 右摄卡通识别测试 */
                char id_char = '?';
                uart_protocol_printf("[ID] cartoon request...\r\n");
                vision_identify_request(VISION_ID_CARTOON);
                uint8 ret = vision_identify_wait_result(&id_char, 3000);
                if (ret == 0)
                    uart_protocol_printf("[ID] cartoon => @%c\r\n", id_char);
                else if (ret == 1)
                    uart_protocol_printf("[ID] cartoon TIMEOUT\r\n");
                else
                    uart_protocol_printf("[ID] cartoon FORMAT_ERR\r\n");
            }
            else if (strcmp((const char *)data->prefix, "iddigit") == 0)
            {
                /* 右摄数字识别测试 */
                char id_char = '?';
                uart_protocol_printf("[ID] digit request...\r\n");
                vision_identify_request(VISION_ID_DIGIT);
                uint8 ret = vision_identify_wait_result(&id_char, 3000);
                if (ret == 0)
                    uart_protocol_printf("[ID] digit => @%c\r\n", id_char);
                else if (ret == 1)
                    uart_protocol_printf("[ID] digit TIMEOUT\r\n");
                else
                    uart_protocol_printf("[ID] digit FORMAT_ERR\r\n");
            }
            else if (strcmp((const char *)data->prefix, "solve") == 0)
            {
                do_phase1();
            }
            else if (strcmp((const char *)data->prefix, "solve2") == 0)
            {
                do_phase2();
            }
            else if (strcmp((const char *)data->prefix, "solve3") == 0)
            {
                do_phase3();
            }
            else if (strcmp((const char *)data->prefix, "solveall") == 0)
            {
                do_solve_all();
            }

            uart_protocol_consume();
        }

        /* 与 key_init(10) 的扫描周期保持一致 */
        system_delay_ms(10);
    }
}
