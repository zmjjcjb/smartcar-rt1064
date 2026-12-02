/*********************************************************************************************************************
 * sokoban_solver.c — 推箱子顺序求解器 v5 (基于PC验证版移植)
 *
 * 策略: 匈牙利匹配 → 逐箱子A* → 每次只解1个箱子
 * 关键: A*中当前箱子也作为障碍, 路线生成时排除当前推的箱子
 ********************************************************************************************************************/

#include "sokoban_solver.h"
#include "uart_protocol.h"
#include <string.h>

const int8 sb_dr[4] = { -1, 1, 0, 0 };
const int8 sb_dc[4] = { 0, 0, -1, 1 };

#define CELL_EMPTY  0
#define CELL_WALL   1

static uint8  s_grid[SB_ROWS][SB_COLS];
static uint8  s_init_boxes[SB_MAX_BOXES][2];
static uint8  s_init_targets[SB_MAX_TARGETS][2];
static uint8  s_init_nb, s_init_nt;
static uint8  s_init_pr, s_init_pc;
static uint8  s_has_map;
static uint8  s_match[SB_MAX_BOXES];
static uint8  s_custom_match;           /* 1=使用外部设置的匹配 */
static sb_solution_t s_solution;
static uint8  s_final_pr, s_final_pc;  /* 求解完成后玩家位置 */

/* BFS */
static uint8  s_bfs_vis[SB_ROWS][SB_COLS];
static uint8  s_bq[SB_ROWS * SB_COLS];

/* Zobrist for single-box A* */
static uint32 s_zob_player[SB_ROWS * SB_COLS];
static uint32 s_zob_box[SB_ROWS * SB_COLS];
static uint8  s_zob_inited = 0;

static void ss_init_zob(void)
{
    if (s_zob_inited) return;
    uint32 seed = 123456;
    for (uint16 i = 0; i < SB_ROWS * SB_COLS; i++)
    { seed = seed * 1103515245u + 12345; s_zob_player[i] = seed; }
    for (uint16 i = 0; i < SB_ROWS * SB_COLS; i++)
    { seed = seed * 1103515245u + 12345; s_zob_box[i] = seed; }
    s_zob_inited = 1;
}

/* 单箱子A* */
typedef struct {
    uint8 player;       /* r*COLS+c */
    uint8 box;          /* r*COLS+c */
    uint16 parent;
    uint8  push_dir;
    uint8  g;
    uint16 h;
} ss_state_t;

static ss_state_t s_ss[SB_MAX_STATES];
static uint32  s_ss_hash[SB_HASH_SIZE];
static uint16  s_ss_count;

/* 优先队列 */
static uint16 s_pq_idx[SB_MAX_STATES];
static uint16 s_pq_f[SB_MAX_STATES];
static uint16 s_pq_count;

/* 走路路径 */
static uint8  s_walk_dir[SB_MAX_WALK];

/* ============================================================
 * 基础
 * ============================================================ */
static uint8 is_wall(uint8 r, uint8 c)
{ return (r >= SB_ROWS || c >= SB_COLS) ? 1 : (s_grid[r][c] == CELL_WALL); }

static uint16 manhattan(uint8 a, uint8 b)
{ return (uint16)abs((int)(a / SB_COLS) - (int)(b / SB_COLS))
       + (uint16)abs((int)(a % SB_COLS) - (int)(b % SB_COLS)); }

/* ============================================================
 * 匈牙利匹配
 * ============================================================ */
static void compute_matching(void)
{
    uint16 dm[SB_MAX_BOXES][SB_MAX_TARGETS];
    for (uint8 i = 0; i < s_init_nb; i++)
        for (uint8 j = 0; j < s_init_nt; j++)
            dm[i][j] = manhattan(s_init_boxes[i][0] * SB_COLS + s_init_boxes[i][1],
                                 s_init_targets[j][0] * SB_COLS + s_init_targets[j][1]);
    uint8 full = (1 << s_init_nb) - 1;
    uint16 dp[1 << SB_MAX_BOXES];
    uint8 par[1 << SB_MAX_BOXES];
    dp[0] = 0;
    for (uint8 m = 1; m <= full; m++) {
        dp[m] = 0xFFFF;
        uint8 bi = 0; for (uint8 t = m; t; t >>= 1) bi += (t & 1); bi--;
        for (uint8 j = 0; j < s_init_nt; j++) {
            if (!(m & (1 << j))) continue;
            uint16 p = dp[m ^ (1 << j)];
            if (p != 0xFFFF) { uint16 c = p + dm[bi][j]; if (c < dp[m]) { dp[m] = c; par[m] = j; } }
        }
    }
    uint8 m = full;
    while (m) {
        uint8 bi = 0; for (uint8 t = m; t; t >>= 1) bi += (t & 1); bi--;
        s_match[bi] = par[m]; m ^= (1 << par[m]);
    }
}

/* ============================================================
 * BFS: 当前箱子也作为障碍
 * ============================================================ */
static void ss_bfs(uint8 player, uint8 cur_box, uint8 other_boxes[], uint8 other_nb)
{
    memset(s_bfs_vis, 0, sizeof(s_bfs_vis));
    uint8 h = 0, t = 0;
    s_bfs_vis[player / SB_COLS][player % SB_COLS] = 1;
    s_bq[t++] = player;
    while (h < t) {
        uint8 p = s_bq[h++]; uint8 r = p / SB_COLS, c = p % SB_COLS;
        for (uint8 d = 0; d < 4; d++) {
            int nr = (int)r + sb_dr[d], nc = (int)c + sb_dc[d];
            if (nr < 0 || nr >= SB_ROWS || nc < 0 || nc >= SB_COLS) continue;
            if (s_bfs_vis[nr][nc] || is_wall((uint8)nr, (uint8)nc)) continue;
            uint8 pos = (uint8)(nr * SB_COLS + nc);
            uint8 blk = 0;
            if (pos == cur_box) blk = 1;  /* 当前箱子也是障碍 */
            for (uint8 i = 0; i < other_nb; i++)
                if (other_boxes[i] == pos) { blk = 1; break; }
            if (blk) continue;
            s_bfs_vis[nr][nc] = 1;
            s_bq[t++] = pos;
        }
    }
}

/* BFS找路 (走路用, 排除当前推的箱子) */
static int8 bfs_walk(uint8 from, uint8 to, uint8 boxes[], uint8 nb, uint8 *dirs, uint8 *out_len)
{
    if (from == to) { *out_len = 0; return 0; }
    if (is_wall(to / SB_COLS, to % SB_COLS)) return -1;
    for (uint8 i = 0; i < nb; i++) if (boxes[i] == to) return -1;

    static uint8 par[SB_ROWS * SB_COLS];
    static uint8 pdir[SB_ROWS * SB_COLS];
    memset(par, 0xFF, sizeof(par));
    uint8 h = 0, t = 0;
    par[from] = 0xFE;
    s_bq[t++] = from;
    while (h < t) {
        uint8 p = s_bq[h++]; uint8 r = p / SB_COLS, c = p % SB_COLS;
        for (uint8 d = 0; d < 4; d++) {
            int nr = (int)r + sb_dr[d], nc = (int)c + sb_dc[d];
            if (nr < 0 || nr >= SB_ROWS || nc < 0 || nc >= SB_COLS) continue;
            uint8 np = (uint8)(nr * SB_COLS + nc);
            if (par[np] != 0xFF || is_wall((uint8)nr, (uint8)nc)) continue;
            uint8 blk = 0;
            for (uint8 i = 0; i < nb; i++) if (boxes[i] == np) { blk = 1; break; }
            if (blk) continue;
            par[np] = p; pdir[np] = d;
            if (np == to) {
                uint8 l = 0; uint8 cur = to;
                while (par[cur] != 0xFE) { dirs[l++] = pdir[cur]; cur = par[cur]; }
                for (uint8 a = 0; a < l / 2; a++) { uint8 tmp = dirs[a]; dirs[a] = dirs[l-1-a]; dirs[l-1-a] = tmp; }
                *out_len = l; return 0;
            }
            s_bq[t++] = np;
        }
    }
    return -1;
}

/* ============================================================
 * 单箱子 A* + 路线生成
 * ============================================================ */
static uint8 solve_single_box(uint8 player, uint8 box, uint8 target,
                              uint8 other_boxes[], uint8 other_nb,
                              uint8 *final_r, uint8 *final_c)
{
    s_ss_count = 0; memset(s_ss_hash, 0, sizeof(s_ss_hash)); s_pq_count = 0;
    ss_init_zob();

    uint16 h = manhattan(box, target);
    if (h == 0) { *final_r = player / SB_COLS; *final_c = player % SB_COLS; return 0; }

    s_ss[0].player = player; s_ss[0].box = box;
    s_ss[0].parent = 0xFFFF; s_ss[0].push_dir = 0xFF;
    s_ss[0].g = 0; s_ss[0].h = h;
    s_ss_count = 1;
    { uint32 z = s_zob_player[player] ^ s_zob_box[box];
      uint32 idx = (z * 2654435761u) >> 14 & (SB_HASH_SIZE - 1);
      s_ss_hash[idx] = 1; }
    { s_pq_idx[0] = 0; s_pq_f[0] = h; s_pq_count = 1; }

    while (s_pq_count > 0) {
        /* pop min */
        uint16 bi = 0;
        for (uint16 i = 1; i < s_pq_count; i++) if (s_pq_f[i] < s_pq_f[bi]) bi = i;
        uint16 si = s_pq_idx[bi];
        s_pq_count--; s_pq_idx[bi] = s_pq_idx[s_pq_count]; s_pq_f[bi] = s_pq_f[s_pq_count];

        ss_state_t *cur = &s_ss[si];
        uint8 bp = cur->box, br = bp / SB_COLS, bc = bp % SB_COLS;

        /* BFS: 当前箱子+其他箱子都是障碍 */
        ss_bfs(cur->player, bp, other_boxes, other_nb);

        for (uint8 d = 0; d < 4; d++) {
            int pr = (int)br - sb_dr[d], pc = (int)bc - sb_dc[d];
            if (pr < 0 || pr >= SB_ROWS || pc < 0 || pc >= SB_COLS) continue;
            if (!s_bfs_vis[pr][pc]) continue;

            int nr = (int)br + sb_dr[d], nc = (int)bc + sb_dc[d];
            if (nr < 0 || nr >= SB_ROWS || nc < 0 || nc >= SB_COLS) continue;
            if (is_wall((uint8)nr, (uint8)nc)) continue;
            uint8 np = (uint8)(nr * SB_COLS + nc);
            uint8 blk = 0;
            for (uint8 i = 0; i < other_nb; i++) if (other_boxes[i] == np) { blk = 1; break; }
            if (blk) continue;

            uint8 new_player = bp;
            uint32 zob = s_zob_player[new_player] ^ s_zob_box[np];
            uint32 idx = (zob * 2654435761u) >> 14 & (SB_HASH_SIZE - 1);
            for (;;) {
                if (s_ss_hash[idx] == 0) break;
                ss_state_t *es = &s_ss[s_ss_hash[idx] - 1];
                if (es->player == new_player && es->box == np) goto skip;
                idx = (idx + 1) & (SB_HASH_SIZE - 1);
            }

            uint16 nh = manhattan(np, target);
            if (s_ss_count >= SB_MAX_STATES) { *final_r = player / SB_COLS; *final_c = player % SB_COLS; return 1; }

            ss_state_t *next = &s_ss[s_ss_count];
            next->player = new_player; next->box = np;
            next->parent = si; next->push_dir = d;
            next->g = cur->g + 1; next->h = nh;
            s_ss_hash[idx] = s_ss_count + 1;

            if (nh == 0) {
                /* 回溯推箱序列: path[0]=终点 ... 不含根节点(parent=0xFFFF) */
                uint16 path[SB_MAX_MOVES], len = 0, idx2 = s_ss_count;
                while (idx2 != 0xFFFF && len < SB_MAX_MOVES) {
                    /* 根节点无有效 push_dir, 必须跳过 (与 PC sokoban_seq 一致) */
                    if (s_ss[idx2].parent != 0xFFFF)
                        path[len++] = idx2;
                    idx2 = s_ss[idx2].parent;
                }

                uint8 cur_r = player / SB_COLS, cur_c = player % SB_COLS;
                uint8 cb = box;  /* 当前箱子位置 */

                /* 从第一次推到最后一次 (path 是逆序, 从后往前) */
                for (int16 i = (int16)len - 1; i >= 0; i--) {
                    ss_state_t *s = &s_ss[path[i]];
                    uint8 dir = s->push_dir;
                    /* 推位 = 箱子位置 - 推方向; 必须用 int 防 uint8 下溢 */
                    uint8 walk_to = (uint8)((int)cb - (int)sb_dr[dir] * SB_COLS - (int)sb_dc[dir]);

                    /* 走路障碍: 其他箱子 + 当前箱 (不能穿箱) */
                    uint8 walk_obs[SB_MAX_BOXES]; uint8 walk_nb = 0;
                    for (uint8 j = 0; j < other_nb; j++) walk_obs[walk_nb++] = other_boxes[j];
                    walk_obs[walk_nb++] = cb;

                    if (cur_r * SB_COLS + cur_c != walk_to) {
                        uint8 wdirs[SB_MAX_WALK]; uint8 wlen = 0;
                        if (bfs_walk(cur_r * SB_COLS + cur_c, walk_to, walk_obs, walk_nb, wdirs, &wlen) < 0) {
                            *final_r = cur_r; *final_c = cur_c; return 1;
                        }
                        for (uint8 a = 0; a < wlen; a++) {
                            if (s_solution.move_count >= SB_MAX_WALK) { *final_r = cur_r; *final_c = cur_c; return 1; }
                            s_solution.moves[s_solution.move_count].direction = wdirs[a];
                            s_solution.moves[s_solution.move_count].is_push = 0;
                            s_solution.move_count++;
                            cur_r = (uint8)((int)cur_r + sb_dr[wdirs[a]]);
                            cur_c = (uint8)((int)cur_c + sb_dc[wdirs[a]]);
                        }
                    }

                    /* 推箱 */
                    if (s_solution.move_count >= SB_MAX_WALK) { *final_r = cur_r; *final_c = cur_c; return 1; }
                    s_solution.moves[s_solution.move_count].direction = dir;
                    s_solution.moves[s_solution.move_count].is_push = 1;
                    s_solution.move_count++;
                    s_solution.push_count++;

                    /* 更新: 玩家走到箱子原位, 箱子移到新位 */
                    cur_r = cb / SB_COLS; cur_c = cb % SB_COLS;
                    cb = s->box;
                }
                *final_r = cur_r; *final_c = cur_c;
                return 0;
            }
            s_pq_idx[s_pq_count] = s_ss_count;
            s_pq_f[s_pq_count] = cur->g + 1 + nh;
            s_pq_count++;
            s_ss_count++;
            skip:;
        }
    }
    *final_r = player / SB_COLS; *final_c = player % SB_COLS;
    return 1;
}

/* ============================================================
 * 公共 API
 * ============================================================ */
void sokoban_solver_init(void)
{
    s_has_map = 0; s_init_nb = 0; s_init_nt = 0;
    s_custom_match = 0;
    memset(&s_solution, 0, sizeof(s_solution));
}

uint8 sokoban_solver_load_map(const char *map_str)
{
    uint8 r, c, pf = 0;
    const char *p = map_str;
    s_init_nb = 0; s_init_nt = 0;
    for (r = 0; r < SB_ROWS; r++)
        for (c = 0; c < SB_COLS; c++) {
            while (*p == '\n' || *p == '\r') p++;
            if (!*p) return 1;
            switch (*p) {
            case '#': s_grid[r][c] = CELL_WALL; break;
            case '$': s_grid[r][c] = CELL_EMPTY;
                      s_init_boxes[s_init_nb][0]=r; s_init_boxes[s_init_nb][1]=c; s_init_nb++; break;
            case '.': s_grid[r][c] = CELL_EMPTY;
                      s_init_targets[s_init_nt][0]=r; s_init_targets[s_init_nt][1]=c; s_init_nt++; break;
            case '*': s_grid[r][c] = CELL_EMPTY;
                      s_init_boxes[s_init_nb][0]=r; s_init_boxes[s_init_nb][1]=c; s_init_nb++;
                      s_init_targets[s_init_nt][0]=r; s_init_targets[s_init_nt][1]=c; s_init_nt++; break;
            case '@': s_grid[r][c] = CELL_EMPTY; s_init_pr=r; s_init_pc=c; pf=1; break;
            case '+': s_grid[r][c] = CELL_EMPTY;
                      s_init_targets[s_init_nt][0]=r; s_init_targets[s_init_nt][1]=c; s_init_nt++;
                      s_init_pr=r; s_init_pc=c; pf=1; break;
            default:  s_grid[r][c] = CELL_EMPTY; break;
            }
            p++;
        }
    if (!pf)
        for (r=1;r<SB_ROWS-1&&!pf;r++)
            for(c=1;c<SB_COLS-1&&!pf;c++)
                if(s_grid[r][c]==CELL_EMPTY){
                    uint8 nb=0;for(uint8 i=0;i<s_init_nb;i++)if(s_init_boxes[i][0]==r&&s_init_boxes[i][1]==c){nb=1;break;}
                    if(!nb){s_init_pr=r;s_init_pc=c;pf=1;}}
    if(s_init_nb==0||s_init_nb>SB_MAX_BOXES) return 1;
    if(s_init_nb>s_init_nt) s_init_nb=s_init_nt;
    if(s_init_nt>s_init_nb) s_init_nt=s_init_nb;
    s_has_map = 1; return 0;
}

uint8 sokoban_solver_load_digits(const uint8 *digits)
{
    uint8 r, c, pf = 0;
    s_init_nb = 0; s_init_nt = 0;
    for (r = 0; r < SB_ROWS; r++)
        for (c = 0; c < SB_COLS; c++) {
            uint8 v = digits[r * SB_COLS + c];
            switch (v) {
            case 1: s_grid[r][c] = CELL_WALL; break;
            case 2: s_grid[r][c] = CELL_EMPTY;
                    s_init_boxes[s_init_nb][0]=r; s_init_boxes[s_init_nb][1]=c; s_init_nb++; break;
            case 3: s_grid[r][c] = CELL_EMPTY;
                    s_init_targets[s_init_nt][0]=r; s_init_targets[s_init_nt][1]=c; s_init_nt++; break;
            case 4: s_grid[r][c] = CELL_EMPTY;
                    s_init_boxes[s_init_nb][0]=r; s_init_boxes[s_init_nb][1]=c; s_init_nb++;
                    s_init_targets[s_init_nt][0]=r; s_init_targets[s_init_nt][1]=c; s_init_nt++; break;
            case 5: s_grid[r][c] = CELL_EMPTY; s_init_pr=r; s_init_pc=c; pf=1; break;
            default: s_grid[r][c] = CELL_EMPTY; break;
            }
        }
    if(!pf) for(r=1;r<SB_ROWS-1&&!pf;r++)for(c=1;c<SB_COLS-1&&!pf;c++)if(s_grid[r][c]==CELL_EMPTY){s_init_pr=r;s_init_pc=c;pf=1;}
    if(s_init_nb==0||s_init_nb>SB_MAX_BOXES) return 1;
    if(s_init_nb>s_init_nt) s_init_nb=s_init_nt;
    if(s_init_nt>s_init_nb) s_init_nt=s_init_nb;
    s_has_map = 1; return 0;
}

const sb_solution_t* sokoban_solver_run(uint32 max_iterations)
{
    memset(&s_solution, 0, sizeof(s_solution));
    if (!s_has_map) { s_solution.result_code = SB_ERR_NO_MAP; return &s_solution; }

    if (!s_custom_match)
        compute_matching();
    uart_protocol_printf("[SB] Match: ");
    for (uint8 i = 0; i < s_init_nb; i++)
        uart_protocol_printf("b%d->t%d ", i, s_match[i]);
    uart_protocol_printf("\r\n");

    uint8 player = s_init_pr * SB_COLS + s_init_pc;
    uint8 cur_boxes[SB_MAX_BOXES], cur_box_id[SB_MAX_BOXES];
    uint8 cur_targets[SB_MAX_TARGETS], cur_target_id[SB_MAX_TARGETS];
    uint8 cur_nb = s_init_nb, cur_nt = s_init_nt;
    for (uint8 i = 0; i < s_init_nb; i++) {
        cur_boxes[i] = s_init_boxes[i][0] * SB_COLS + s_init_boxes[i][1];
        cur_box_id[i] = i;
    }
    for (uint8 i = 0; i < s_init_nt; i++) {
        cur_targets[i] = s_init_targets[i][0] * SB_COLS + s_init_targets[i][1];
        cur_target_id[i] = i;
    }

    uint8 solved = 0;
    while (cur_nb > 0 && cur_nt > 0) {
        uint8 tried[SB_MAX_BOXES][SB_MAX_TARGETS] = {{0}};
        uint8 progressed = 0;
        uint8 pair_count = (uint8)(cur_nb * cur_nt);

        /* 当前最近配对失败时继续尝试其他完整配对，绝不保留半截动作。 */
        for (uint8 attempt = 0; attempt < pair_count && !progressed; attempt++) {
            uint8 best_i = 0xFF, best_tgt = 0xFF;
            uint16 best_cost = 0xFFFF;
            for (uint8 i = 0; i < cur_nb; i++) {
                for (uint8 t = 0; t < cur_nt; t++) {
                    if (tried[i][t]) continue;
                    if (s_custom_match && s_match[cur_box_id[i]] != cur_target_id[t]) continue;
                    uint16 d = manhattan(cur_boxes[i], cur_targets[t]);
                    if (d < best_cost) { best_cost = d; best_i = i; best_tgt = t; }
                }
            }
            if (best_i == 0xFF) break;
            tried[best_i][best_tgt] = 1;

            uint8 final_r = player / SB_COLS, final_c = player % SB_COLS;
            uint8 ret = 0;
            if (best_cost != 0) {
                uint8 other_boxes[SB_MAX_BOXES], other_nb = 0;
                for (uint8 j = 0; j < cur_nb; j++)
                    if (j != best_i) other_boxes[other_nb++] = cur_boxes[j];

                uint16 move_before = s_solution.move_count;
                uint16 push_before = s_solution.push_count;
                ret = solve_single_box(player, cur_boxes[best_i], cur_targets[best_tgt],
                                       other_boxes, other_nb, &final_r, &final_c);
                if (ret) {
                    s_solution.move_count = move_before;
                    s_solution.push_count = push_before;
                    uart_protocol_printf("[SB] skip box(%d,%d)->tgt(%d,%d)\r\n",
                                         cur_boxes[best_i]/SB_COLS+1, cur_boxes[best_i]%SB_COLS+1,
                                         cur_targets[best_tgt]/SB_COLS+1, cur_targets[best_tgt]%SB_COLS+1);
                    continue;
                }
            }

            player = final_r * SB_COLS + final_c;
            for (uint8 j = best_i; j < cur_nb - 1; j++) {
                cur_boxes[j] = cur_boxes[j + 1];
                cur_box_id[j] = cur_box_id[j + 1];
            }
            cur_nb--;
            for (uint8 j = best_tgt; j < cur_nt - 1; j++) {
                cur_targets[j] = cur_targets[j + 1];
                cur_target_id[j] = cur_target_id[j + 1];
            }
            cur_nt--;
            solved++;
            progressed = 1;
        }

        if (!progressed) break;
    }

    s_final_pr = player / SB_COLS;
    s_final_pc = player % SB_COLS;
    s_solution.result_code = (solved == s_init_nb) ? SB_OK
                              : (solved > 0 ? SB_PARTIAL : SB_ERR_UNSOLVABLE);
    uart_protocol_printf("[SB] Done %d/%d, %d steps, player end=(%d,%d), result=%d\r\n",
                         solved, s_init_nb, s_solution.move_count,
                         s_final_pr, s_final_pc, s_solution.result_code);
    return &s_solution;
}

void sokoban_solver_get_final_pos(uint8 *row, uint8 *col)
{
    if (row) *row = s_final_pr;
    if (col) *col = s_final_pc;
}

void sokoban_solver_set_matching(const uint8 *match)
{
    if (!match) { s_custom_match = 0; return; }
    for (uint8 i = 0; i < s_init_nb; i++)
        s_match[i] = match[i];
    s_custom_match = 1;
}

void sokoban_solver_print_map(void)
{
    uart_protocol_printf("\r\n[MAP]\r\n");
    for (uint8 r = 0; r < SB_ROWS; r++) {
        char line[SB_COLS + 3];
        for (uint8 c = 0; c < SB_COLS; c++) {
            if (r == s_init_pr && c == s_init_pc) { line[c] = '@'; continue; }
            uint8 ib = 0, it = 0;
            for (uint8 i = 0; i < s_init_nb; i++) if (s_init_boxes[i][0]==r && s_init_boxes[i][1]==c) { ib=1; break; }
            for (uint8 i = 0; i < s_init_nt; i++) if (s_init_targets[i][0]==r && s_init_targets[i][1]==c) { it=1; break; }
            line[c] = (ib&&it)?'*':ib?'$':it?'.':s_grid[r][c]==CELL_WALL?'#':'-';
        }
        line[SB_COLS]='\r'; line[SB_COLS+1]='\n'; line[SB_COLS+2]='\0';
        uart_protocol_send_string(line);
    }
    uart_protocol_printf("B:%d T:%d\r\n", s_init_nb, s_init_nt);
}

void sokoban_solver_print_solution(const sb_solution_t *sol)
{
    static const char *dn[] = { "UP", "DOWN", "LEFT", "RIGHT" };
    if (!sol || (sol->result_code != SB_OK && sol->result_code != SB_PARTIAL)) {
        uart_protocol_printf("[SOL] fail %d\r\n", sol ? sol->result_code : 0); return;
    }
    uart_protocol_printf("\r\n===== %s SOLUTION =====\r\n",
                         sol->result_code == SB_PARTIAL ? "PARTIAL" : "FULL");
    uart_protocol_printf("Pushes:%d Walks:%d Total:%d\r\n",
                         sol->push_count, sol->move_count - sol->push_count, sol->move_count);
    for (uint16 i = 0; i < sol->move_count; i++) {
        uart_protocol_printf(" %3d: %s %s\r\n", i+1,
                             sol->moves[i].is_push ? "PUSH" : "WALK",
                             dn[sol->moves[i].direction]);
    }
    uart_protocol_printf("====================\r\n\r\n");
}
