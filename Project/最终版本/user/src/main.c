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

#define PHASE_OK            (0)
#define PHASE_LOGIC_FAIL    (1)
#define PHASE_HW_FAIL       (2)
#define HOME_ROW            (5)
#define HOME_COL            (0)
#define PHASE_PAUSE_MS      (3000)

static uint8 s_pose_r = HOME_ROW;
static uint8 s_pose_c = HOME_COL;
static uint8 s_pose_valid = 1;
static uint8 s_motion_failed = 0;

/* 比赛模式: 1=上电自动跑完整流程 (阶段一+二+三), 不等串口命令
 *           0=调试模式, 等 PC 发 solve/solve2/solveall */
#define MODE_AUTO           (0)  /* 0=调试等命令, 1=上电自动跑 (全部测完再改1) */

/* ================================================================
 * solve2 辅助函数
 * ================================================================ */

/* 方向→转向角度 (车头朝上=0°) */
static float dir_to_angle(uint8 dir)
{
    switch (dir)
    {
        case SB_DIR_UP:    return   0.0f;
        case SB_DIR_DOWN:  return 180.0f;
        case SB_DIR_LEFT:  return 270.0f;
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

    if (motion_control_go_xy(dx, dy) != 0)
    {
        s_motion_failed = 1;
        return 1;
    }
    system_delay_ms(20);
    while (w < 8000)
    {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    if (w >= 8000)
    {
        s_motion_failed = 1;
        return 1;
    }

    *cur_r = tar_r;
    *cur_c = tar_c;
    s_pose_r = tar_r;
    s_pose_c = tar_c;
    s_pose_valid = 1;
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
            if (ch == '#' || ch == '$' || ch == '*') continue;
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
        if (step_to(cur_r, cur_c, tr, tc) != 0)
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

/* 无视地形，先上下再左右直线回到 (row=5,col=0)。返回 0=成功，1=硬件失败。 */
static uint8 return_home_direct(uint8 from_r, uint8 from_c, const char *tag)
{
    int8 x_cells = (int8)from_r - (int8)HOME_ROW;
    int8 y_cells = (int8)HOME_COL - (int8)from_c;
    float dx_mm, dy_mm;
    uint32 w;
    uint8 ret;

    uart_protocol_printf("[%s] return: from=(%d,%d) to=(x=0,y=5) cells x=%d y=%d\r\n",
                         tag, from_r, from_c, (int)x_cells, (int)y_cells);
    motion_control_stop();
    system_delay_ms(500);

    if (!motion_control_imu_available())
    {
        uart_protocol_printf("[%s] return abort: IMU unavailable\r\n", tag);
        return 1;
    }

    if (x_cells != 0)
    {
        dx_mm = (x_cells < 0) ? (float)x_cells * 180.0f
                              : (float)x_cells * 200.0f;
        ret = motion_control_go_xy(dx_mm, 0.0f);
        if (ret != 0) return 1;
        system_delay_ms(20);
        w = 0;
        while (w < 15000)
        {
            if (motion_control_is_done()) break;
            system_delay_ms(10);
            w += 10;
        }
        motion_control_stop();
        if (w >= 15000)
        {
            uart_protocol_printf("[%s] return X timeout\r\n", tag);
            return 1;
        }
        system_delay_ms(500);
    }

    if (y_cells != 0)
    {
        dy_mm = motion_control_correct_y_distance((float)y_cells * 200.0f);
        ret = motion_control_go_xy(0.0f, dy_mm);
        if (ret != 0) return 1;
        system_delay_ms(20);
        w = 0;
        while (w < 15000)
        {
            if (motion_control_is_done()) break;
            system_delay_ms(10);
            w += 10;
        }
        motion_control_stop();
        if (w >= 15000)
        {
            uart_protocol_printf("[%s] return Y timeout\r\n", tag);
            return 1;
        }
    }

    s_pose_r = HOME_ROW;
    s_pose_c = HOME_COL;
    s_pose_valid = 1;
    uart_protocol_printf("[%s] home reached (x=0,y=5)\r\n", tag);
    return 0;
}

static void phase_pause(const char *tag)
{
    uart_protocol_printf("[%s] home pause %dms\r\n", tag, PHASE_PAUSE_MS);
    system_delay_ms(PHASE_PAUSE_MS);
}

/* ================================================================
 * 共用: 从发车区 (5,0) → 右1格 → 上1格 → (4,1) 到达建图位置
 * ================================================================ */
static uint8 move_from_home_to_scan(void)
{
    float dy;
    uint32_t w;
    uint8 ret;

    if (!motion_control_imu_available()) return 1;

    /* 右移 1 格 */
    dy = motion_control_correct_y_distance(200.0f);
    uart_protocol_printf("[MOVE] right 1 cell (%.0f mm)...\r\n", dy);
    ret = motion_control_go_xy(0, dy);
    if (ret != 0) return 1;
    system_delay_ms(20);
    w = 0;
    while (w < 10000) {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    if (w >= 10000) return 1;
    system_delay_ms(500);

    /* 上移 1 格 */
    uart_protocol_printf("[MOVE] up 1 cell (205 mm)...\r\n");
    ret = motion_control_go_xy(205.0f, 0);
    if (ret != 0) return 1;
    system_delay_ms(20);
    w = 0;
    while (w < 10000) {
        if (motion_control_is_done()) break;
        system_delay_ms(10); w += 10;
    }
    motion_control_stop();
    if (w >= 10000) return 1;
    system_delay_ms(500);

    s_pose_r = 4;
    s_pose_c = 1;
    s_pose_valid = 1;
    uart_protocol_printf("[MOVE] at scan pos (4,1), settle 0.5s...\r\n");
    system_delay_ms(500);
    return 0;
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
    uint8 phase_result = PHASE_OK;
    uint8 solver_loaded = 0;

    /* 从发车区移动到建图位置 */
    s_motion_failed = 0;
    s_pose_r = HOME_ROW;
    s_pose_c = HOME_COL;
    s_pose_valid = 1;
    if (move_from_home_to_scan() != 0)
    {
        uart_protocol_printf("[PHASE] move to scan failed\r\n");
        motion_control_stop();
        return PHASE_HW_FAIL;
    }
    s_pose_r = P1_ROW;
    s_pose_c = P1_COL;
    s_pose_valid = 1;

    uart_protocol_printf("[P1] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P1] SCAN fail, return home\r\n");
        if (return_home_direct(s_pose_r, s_pose_c, "P1") != 0)
            return PHASE_HW_FAIL;
        vision_map_consume();
        return PHASE_LOGIC_FAIL;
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
        if (ret == 0)
        {
            const sb_solution_t *sol;
            sb_exec_plan_t plan;
            solver_loaded = 1;
            sokoban_solver_print_map();
            sol = sokoban_solver_run(50000);
            sokoban_solver_print_solution(sol);

            if (sol && (sol->result_code == SB_OK || sol->result_code == SB_PARTIAL)
                && sol->move_count > 0)
            {
                ret = sokoban_executor_build(sol, &plan);
                if (ret == 0)
                {
                    sokoban_executor_print_plan(&plan);
                    uart_protocol_printf("[P1] exec %s...\r\n",
                                         sol->result_code == SB_PARTIAL ? "partial" : "full");
                    ret = sokoban_executor_run(&plan);
                    if (ret != 0)
                    {
                        motion_control_stop();
                        return PHASE_HW_FAIL;
                    }
                    sokoban_solver_get_final_pos(&s_pose_r, &s_pose_c);
                    s_pose_valid = 1;
                }
            }

            if (!sol || sol->result_code != SB_OK)
                phase_result = PHASE_LOGIC_FAIL;
        }
        else
        {
            uart_protocol_printf("[P1] invalid map, return from scan position\r\n");
            phase_result = PHASE_LOGIC_FAIL;
        }
    }

    if (solver_loaded && !s_pose_valid)
        sokoban_solver_get_final_pos(&s_pose_r, &s_pose_c);
    if (return_home_direct(s_pose_r, s_pose_c, "P1") != 0)
        return PHASE_HW_FAIL;

    vision_map_consume();
    return phase_result;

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
    s_motion_failed = 0;
    s_pose_r = HOME_ROW;
    s_pose_c = HOME_COL;
    s_pose_valid = 1;
    if (move_from_home_to_scan() != 0)
    {
        uart_protocol_printf("[PHASE] move to scan failed\r\n");
        motion_control_stop();
        return PHASE_HW_FAIL;
    }

    uart_protocol_printf("[P2] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P2] SCAN fail, return home\r\n");
        if (return_home_direct(s_pose_r, s_pose_c, "P2") != 0)
            return PHASE_HW_FAIL;
        vision_map_consume();
        return PHASE_LOGIC_FAIL;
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
        s_pose_r = cur_r;
        s_pose_c = cur_c;
        s_pose_valid = 1;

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

        /* 回建图起点后再求解；移动失败不得继续执行错误坐标的解。 */
        if (!walk_one_by_one(&cur_r, &cur_c, P2_START_R, P2_START_C, map_buf))
            return s_motion_failed ? PHASE_HW_FAIL : PHASE_LOGIC_FAIL;
        if (motion_control_turn(0.0f) != 0 || wait_yaw_stable(0.0f, 3000) != 0)
            return PHASE_HW_FAIL;

        map_buf[P2_START_R * VISION_MAP_COLS + P2_START_C] = '@';

        sokoban_solver_init();
        {
            uint8 ret = sokoban_solver_load_map(map_buf);
            uart_protocol_printf("[P2] load ret=%d\r\n", ret);
            if (ret != 0) return PHASE_LOGIC_FAIL;
            sokoban_solver_set_matching(match);

            sokoban_solver_print_map();
            {
                const sb_solution_t *sol = sokoban_solver_run(50000);
                sokoban_solver_print_solution(sol);
                if (!sol || (sol->result_code != SB_OK && sol->result_code != SB_PARTIAL))
                {
                    uart_protocol_printf("[P2] no executable solution\r\n");
                    return PHASE_LOGIC_FAIL;
                }

                if (sol->move_count > 0)
                {
                    sb_exec_plan_t plan;
                    if (sokoban_executor_build(sol, &plan) != 0)
                        return PHASE_LOGIC_FAIL;
                    sokoban_executor_print_plan(&plan);
                    uart_protocol_printf("[P2] exec %s...\r\n",
                                         sol->result_code == SB_PARTIAL ? "partial" : "full");
                    ret = sokoban_executor_run(&plan);
                    uart_protocol_printf("[P2] exec ret=%d\r\n", ret);
                    if (ret != 0) return PHASE_HW_FAIL;
                }
                sokoban_solver_get_final_pos(&s_pose_r, &s_pose_c);
                s_pose_valid = 1;
                if (sol->result_code == SB_PARTIAL)
                {
                    if (return_home_direct(s_pose_r, s_pose_c, "P2") != 0)
                        return PHASE_HW_FAIL;
                    vision_map_consume();
                    return PHASE_LOGIC_FAIL;
                }
            }
        }

        if (return_home_direct(s_pose_r, s_pose_c, "P2") != 0)
            return PHASE_HW_FAIL;
    }

    vision_map_consume();
    return PHASE_OK;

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
    s_motion_failed = 0;
    s_pose_r = HOME_ROW;
    s_pose_c = HOME_COL;
    s_pose_valid = 1;
    if (move_from_home_to_scan() != 0)
    {
        uart_protocol_printf("[PHASE] move to scan failed\r\n");
        motion_control_stop();
        return PHASE_HW_FAIL;
    }

    uart_protocol_printf("[P3] SCAN...\r\n");
    vision_map_request_scan();
    if (!vision_map_wait_result(VISION_MAP_TIMEOUT_MS))
    {
        uart_protocol_printf("[P3] SCAN fail, return home\r\n");
        if (return_home_direct(s_pose_r, s_pose_c, "P3") != 0)
            return PHASE_HW_FAIL;
        vision_map_consume();
        return PHASE_LOGIC_FAIL;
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
        s_pose_r = cur_r;
        s_pose_c = cur_c;
        s_pose_valid = 1;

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
                uart_protocol_printf("[P3] ID incomplete, solve known pairs only\r\n");
            }
        }

        /* 回建图起点后再求解；移动失败不得继续执行错误坐标的解。 */
        if (!walk_one_by_one(&cur_r, &cur_c, P3_START_R, P3_START_C, map_buf))
            return s_motion_failed ? PHASE_HW_FAIL : PHASE_LOGIC_FAIL;
        if (motion_control_turn(0.0f) != 0 || wait_yaw_stable(0.0f, 3000) != 0)
            return PHASE_HW_FAIL;

        map_buf[P3_START_R * SB_BOMB_COLS + P3_START_C] = '@';

        /* 使用炸弹求解器 */
        sokoban_bomb_solver_init();
        {
            uint8 ret = sokoban_bomb_solver_load_map(map_buf);
            uart_protocol_printf("[P3] load ret=%d\r\n", ret);
            if (ret != 0) return PHASE_LOGIC_FAIL;
            sokoban_bomb_solver_set_matching(match);

            sokoban_bomb_solver_print_map();
            {
                const sb_bomb_solution_t *sol = sokoban_bomb_solver_run(50000);
                sokoban_bomb_solver_print_solution(sol);
                if (!sol || (sol->result_code != SB_BOMB_OK
                             && sol->result_code != SB_BOMB_PARTIAL))
                {
                    uart_protocol_printf("[P3] no executable solution\r\n");
                    return PHASE_LOGIC_FAIL;
                }

                if (sol->move_count > 0)
                {
                    sokoban_bomb_executor_init();
                    ret = sokoban_bomb_executor_run(sol, P3_START_R, P3_START_C);
                    uart_protocol_printf("[P3] exec %s ret=%d\r\n",
                                         sol->result_code == SB_BOMB_PARTIAL ? "partial" : "full", ret);
                    if (ret != SB_BOMB_EXEC_OK) return PHASE_HW_FAIL;
                }
                sokoban_bomb_solver_get_final_pos(&s_pose_r, &s_pose_c);
                s_pose_valid = 1;
                if (sol->result_code == SB_BOMB_PARTIAL)
                {
                    if (return_home_direct(s_pose_r, s_pose_c, "P3") != 0)
                        return PHASE_HW_FAIL;
                    vision_map_consume();
                    return PHASE_LOGIC_FAIL;
                }
            }
        }

        if (return_home_direct(s_pose_r, s_pose_c, "P3") != 0)
            return PHASE_HW_FAIL;
    }

    vision_map_consume();
    return PHASE_OK;

    #undef P3_HOME_R
    #undef P3_HOME_C
    #undef P3_START_R
    #undef P3_START_C
    #undef P3_ID_TIMEOUT
}

static uint8 finish_phase(uint8 result, const char *tag)
{
    if (result == PHASE_HW_FAIL || s_motion_failed)
    {
        motion_control_stop();
        uart_protocol_printf("[%s] hardware failure, stop competition flow\r\n", tag);
        return PHASE_HW_FAIL;
    }

    if (s_pose_valid && (s_pose_r != HOME_ROW || s_pose_c != HOME_COL))
    {
        if (return_home_direct(s_pose_r, s_pose_c, tag) != 0)
        {
            motion_control_stop();
            return PHASE_HW_FAIL;
        }
    }
    phase_pause(tag);
    return result;
}

/* 统一执行三关；逻辑失败回家后继续，硬件失败立即终止。 */
static void do_solve_all(void)
{
    uint8 ret;

    s_pose_r = HOME_ROW;
    s_pose_c = HOME_COL;
    s_pose_valid = 1;
    s_motion_failed = 0;

    uart_protocol_printf("[ALL] === phase1 start ===\r\n");
    ret = finish_phase(do_phase1(), "P1");
    uart_protocol_printf("[ALL] phase1 ret=%d\r\n", ret);
    if (ret == PHASE_HW_FAIL) return;

    uart_protocol_printf("[ALL] === phase2 start ===\r\n");
    ret = finish_phase(do_phase2(), "P2");
    uart_protocol_printf("[ALL] phase2 ret=%d\r\n", ret);
    if (ret == PHASE_HW_FAIL) return;

    uart_protocol_printf("[ALL] === phase3 start ===\r\n");
    ret = finish_phase(do_phase3(), "P3");
    uart_protocol_printf("[ALL] phase3 ret=%d\r\n", ret);
    if (ret == PHASE_HW_FAIL) return;

    uart_protocol_printf("[ALL] === done at home (x=0,y=5) ===\r\n");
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
    uart_protocol_printf("[AUTO] === start three phases ===\r\n");
    do_solve_all();
    uart_protocol_printf("[AUTO] === done ===\r\n");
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
            finish_phase(do_phase1(), "P1");
        }
        else if (key_get_state(KEY_2) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_2);
            uart_protocol_printf("[KEY2] solve2\r\n");
            finish_phase(do_phase2(), "P2");
        }
        else if (key_get_state(KEY_3) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_3);
            uart_protocol_printf("[KEY3] solve3\r\n");
            finish_phase(do_phase3(), "P3");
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
                finish_phase(do_phase1(), "P1");
            }
            else if (strcmp((const char *)data->prefix, "solve2") == 0)
            {
                finish_phase(do_phase2(), "P2");
            }
            else if (strcmp((const char *)data->prefix, "solve3") == 0)
            {
                finish_phase(do_phase3(), "P3");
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
