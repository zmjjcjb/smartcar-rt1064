/*********************************************************************************************************************
 * sokoban_bomb_solver.c — 带炸弹的推箱子求解器
 *
 * 策略: 匈牙利匹配 → 逐箱子A* → 遇墙用炸弹炸开
 * 关键: 炸弹推到墙爆炸, 3x3范围墙消失
 ********************************************************************************************************************/

#include "sokoban_bomb_solver.h"
#include "uart_protocol.h"
#include <string.h>

const int8 sb_bomb_dr[4] = { -1, 1, 0, 0 };
const int8 sb_bomb_dc[4] = { 0, 0, -1, 1 };

#define CELL_EMPTY  0
#define CELL_WALL   1

static uint8  s_grid[SB_BOMB_ROWS][SB_BOMB_COLS];
static uint8  s_init_boxes[SB_BOMB_MAX_BOXES][2];
static uint8  s_init_targets[SB_BOMB_MAX_TARGETS][2];
static uint8  s_init_bombs[SB_BOMB_MAX_BOMBS][2];
static uint8  s_init_nb, s_init_nt, s_init_nbo;
static uint8  s_init_pr, s_init_pc;
static uint8  s_has_map;
static uint8  s_match[SB_BOMB_MAX_BOXES];
static uint8  s_custom_match;
static sb_bomb_solution_t s_solution;
static uint8  s_final_pr, s_final_pc;

/* BFS */
static uint8  s_bfs_vis[SB_BOMB_ROWS][SB_BOMB_COLS];
static uint8  s_bq[SB_BOMB_ROWS * SB_BOMB_COLS];

/* A*状态 */
typedef struct {
    uint8 player;
    uint8 box;
    uint16 parent;
    uint8  push_dir;
    uint8  g;
    uint16 h;
} ss_state_t;

static ss_state_t s_ss[SB_BOMB_MAX_STATES];
static uint32  s_ss_hash[SB_BOMB_HASH_SIZE];
static uint16  s_ss_count;

/* 优先队列 */
static uint16 s_pq_idx[SB_BOMB_MAX_STATES];
static uint16 s_pq_f[SB_BOMB_MAX_STATES];
static uint16 s_pq_count;

/* Zobrist */
static uint32 s_zob_player[SB_BOMB_ROWS * SB_BOMB_COLS];
static uint32 s_zob_box[SB_BOMB_ROWS * SB_BOMB_COLS];
static uint8  s_zob_inited = 0;

static void init_zob(void)
{
    if (s_zob_inited) return;
    uint32 seed = 123456;
    for (uint16 i = 0; i < SB_BOMB_ROWS * SB_BOMB_COLS; i++)
    { seed = seed * 1103515245u + 12345; s_zob_player[i] = seed; }
    for (uint16 i = 0; i < SB_BOMB_ROWS * SB_BOMB_COLS; i++)
    { seed = seed * 1103515245u + 12345; s_zob_box[i] = seed; }
    s_zob_inited = 1;
}

/* ============================================================
 * 基础函数
 * ============================================================ */
static uint8 is_wall(uint8 r, uint8 c)
{ return (r >= SB_BOMB_ROWS || c >= SB_BOMB_COLS) ? 1 : (s_grid[r][c] == CELL_WALL); }

static uint8 is_border(uint8 r, uint8 c)
{ return (r == 0 || r == SB_BOMB_ROWS - 1 || c == 0 || c == SB_BOMB_COLS - 1); }

static uint16 manhattan(uint8 a, uint8 b)
{ return (uint16)abs((int)(a / SB_BOMB_COLS) - (int)(b / SB_BOMB_COLS))
       + (uint16)abs((int)(a % SB_BOMB_COLS) - (int)(b % SB_BOMB_COLS)); }

/* ============================================================
 * 匈牙利匹配
 * ============================================================ */
static void compute_matching(void)
{
    uint16 dm[SB_BOMB_MAX_BOXES][SB_BOMB_MAX_TARGETS];
    for (uint8 i = 0; i < s_init_nb; i++)
        for (uint8 j = 0; j < s_init_nt; j++)
            dm[i][j] = manhattan(s_init_boxes[i][0] * SB_BOMB_COLS + s_init_boxes[i][1],
                                 s_init_targets[j][0] * SB_BOMB_COLS + s_init_targets[j][1]);
    uint8 full = (1 << s_init_nb) - 1;
    uint16 dp[1 << SB_BOMB_MAX_BOXES];
    uint8 par[1 << SB_BOMB_MAX_BOXES];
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
    uart_protocol_printf("[BOMB] Match: ");
    for (uint8 i = 0; i < s_init_nb; i++)
        uart_protocol_printf("b%d->t%d ", i, s_match[i]);
    uart_protocol_printf("\r\n");
}

/* ============================================================
 * 爆炸: 3x3范围, 跳过边界
 * ============================================================ */
static void explode(uint8 wr, uint8 wc)
{
    if (is_border(wr, wc)) return;
    for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
            int nr = wr + dr, nc = wc + dc;
            if (nr < 0 || nr >= SB_BOMB_ROWS || nc < 0 || nc >= SB_BOMB_COLS) continue;
            if (is_border((uint8)nr, (uint8)nc)) continue;
            if (s_grid[nr][nc] == CELL_WALL) {
                s_grid[nr][nc] = CELL_EMPTY;
                uart_protocol_printf("[BOMB] EXPLODE (%d,%d)\r\n", nr, nc);
            }
        }
    }
}

/* ============================================================
 * BFS: 玩家走路 (避开箱子和炸弹)
 * ============================================================ */
static int bfs_walk(uint8 from, uint8 to, uint8 boxes[], uint8 nb,
                    uint8 bombs[], uint8 nbo, uint8 *dirs, uint8 *out_len)
{
    if (from == to) { *out_len = 0; return 0; }
    if (is_wall(to / SB_BOMB_COLS, to % SB_BOMB_COLS)) return -1;
    for (uint8 i = 0; i < nb; i++) if (boxes[i] == to) return -1;
    for (uint8 i = 0; i < nbo; i++) if (bombs[i] == to) return -1;

    static uint8 par[SB_BOMB_ROWS * SB_BOMB_COLS];
    static uint8 pdir[SB_BOMB_ROWS * SB_BOMB_COLS];
    memset(par, 0xFF, sizeof(par));
    uint8 h = 0, t = 0;
    par[from] = 0xFE;
    s_bq[t++] = from;
    while (h < t) {
        uint8 p = s_bq[h++]; uint8 r = p / SB_BOMB_COLS, c = p % SB_BOMB_COLS;
        for (uint8 d = 0; d < 4; d++) {
            int nr = (int)r + sb_bomb_dr[d], nc = (int)c + sb_bomb_dc[d];
            if (nr < 0 || nr >= SB_BOMB_ROWS || nc < 0 || nc >= SB_BOMB_COLS) continue;
            uint8 np = (uint8)(nr * SB_BOMB_COLS + nc);
            if (par[np] != 0xFF || is_wall((uint8)nr, (uint8)nc)) continue;
            uint8 blk = 0;
            for (uint8 i = 0; i < nb; i++) if (boxes[i] == np) { blk = 1; break; }
            if (!blk) for (uint8 i = 0; i < nbo; i++) if (bombs[i] == np) { blk = 1; break; }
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
 * 尝试用炸弹炸墙
 * 返回: 0=成功并更新地图, 1=失败
 * ============================================================ */
static uint8 try_bomb_wall(uint8 wall_pos, uint8 push_dir,
                           uint8 boxes[], uint8 nb,
                           uint8 bombs[], uint8 *nbo,
                           uint8 player, uint8 *new_player)
{
    uint8 wr = wall_pos / SB_BOMB_COLS, wc = wall_pos % SB_BOMB_COLS;

    /* 不能炸边界墙 */
    if (is_border(wr, wc)) return 1;

    /* 找炸弹 */
    for (uint8 bi = 0; bi < *nbo; bi++) {
        uint8 bp = bombs[bi];
        uint8 br = bp / SB_BOMB_COLS, bc = bp % SB_BOMB_COLS;

        /* 检查炸弹能否到达墙旁边的空格 */
        /* 遍历墙的4个相邻格 */
        for (uint8 d = 0; d < 4; d++) {
            int adj_r = (int)wr + sb_bomb_dr[d], adj_c = (int)wc + sb_bomb_dc[d];
            if (adj_r < 0 || adj_r >= SB_BOMB_ROWS || adj_c < 0 || adj_c >= SB_BOMB_COLS) continue;
            if (is_wall((uint8)adj_r, (uint8)adj_c)) continue;

            uint8 adj = (uint8)(adj_r * SB_BOMB_COLS + adj_c);
            /* 检查adj是否被箱子/炸弹占据 */
            uint8 blk = 0;
            for (uint8 i = 0; i < nb; i++) if (boxes[i] == adj) { blk = 1; break; }
            for (uint8 i = 0; i < *nbo; i++) if (bombs[i] == adj && i != bi) { blk = 1; break; }
            if (blk) continue;

            /* 检查推位 (玩家站的位置) */
            uint8 push_d = d ^ 1; /* 推方向: 从adj推向墙 */
            int pr = adj_r - sb_bomb_dr[push_d], pc = adj_c - sb_bomb_dc[push_d];
            if (pr < 0 || pr >= SB_BOMB_ROWS || pc < 0 || pc >= SB_BOMB_COLS) continue;
            if (is_wall((uint8)pr, (uint8)pc)) continue;
            uint8 push_pos = (uint8)(pr * SB_BOMB_COLS + pc);
            blk = 0;
            for (uint8 i = 0; i < nb; i++) if (boxes[i] == push_pos) { blk = 1; break; }
            for (uint8 i = 0; i < *nbo; i++) if (bombs[i] == push_pos) { blk = 1; break; }
            if (blk) continue;

            /* BFS找炸弹到adj的路径 */
            /* 简化: 如果炸弹已在adj, 直接推 */
            if (bp == adj) {
                /* 检查玩家能否到推位 */
                uint8 wdirs[SB_BOMB_MAX_WALK]; uint8 wlen = 0;
                uint8 obs[SB_BOMB_MAX_BOXES + SB_BOMB_MAX_BOMBS]; uint8 obs_nb = 0;
                for (uint8 i = 0; i < nb; i++) obs[obs_nb++] = boxes[i];
                for (uint8 i = 0; i < *nbo; i++) if (i != bi) obs[obs_nb++] = bombs[i];
                if (bfs_walk(player, push_pos, obs, obs_nb, NULL, 0, wdirs, &wlen) == 0) {
                    /* 玩家能到推位, 执行推炸弹 */
                    *new_player = bp; /* 推完后玩家在炸弹原位 */
                    bombs[bi] = bombs[(*nbo) - 1]; (*nbo)--;
                    explode(wr, wc);
                    return 0;
                }
            }
            /* TODO: 炸弹不在adj, 需要BFS找炸弹路径 (简化版暂不实现) */
        }
    }
    return 1;
}

/* ============================================================
 * 单箱子A*求解
 * 返回: 0=成功, 1=失败, 2=需要炸弹
 * ============================================================ */
static uint8 solve_single_box(uint8 player, uint8 box, uint8 target,
                              uint8 other_boxes[], uint8 other_nb,
                              uint8 bombs[], uint8 nbo,
                              uint8 *final_r, uint8 *final_c,
                              uint8 *need_bomb_wall, uint8 *need_bomb_dir)
{
    s_ss_count = 0; memset(s_ss_hash, 0, sizeof(s_ss_hash)); s_pq_count = 0;
    init_zob();

    uint16 h = manhattan(box, target);
    if (h == 0) { *final_r = player / SB_BOMB_COLS; *final_c = player % SB_BOMB_COLS; return 0; }

    s_ss[0].player = player; s_ss[0].box = box;
    s_ss[0].parent = 0xFFFF; s_ss[0].push_dir = 0xFF;
    s_ss[0].g = 0; s_ss[0].h = h;
    s_ss_count = 1;
    { uint32 z = s_zob_player[player] ^ s_zob_box[box];
      uint32 idx = (z * 2654435761u) >> 14 & (SB_BOMB_HASH_SIZE - 1);
      s_ss_hash[idx] = 1; }
    { s_pq_idx[0] = 0; s_pq_f[0] = h; s_pq_count = 1; }

    while (s_pq_count > 0) {
        /* pop min */
        uint16 bi = 0;
        for (uint16 i = 1; i < s_pq_count; i++) if (s_pq_f[i] < s_pq_f[bi]) bi = i;
        uint16 si = s_pq_idx[bi];
        s_pq_count--; s_pq_idx[bi] = s_pq_idx[s_pq_count]; s_pq_f[bi] = s_pq_f[s_pq_count];

        ss_state_t *cur = &s_ss[si];
        uint8 bp = cur->box, br = bp / SB_BOMB_COLS, bc = bp % SB_BOMB_COLS;

        /* BFS */
        memset(s_bfs_vis, 0, sizeof(s_bfs_vis));
        { uint8 h2 = 0, t2 = 0; s_bfs_vis[cur->player / SB_BOMB_COLS][cur->player % SB_BOMB_COLS] = 1;
          s_bq[t2++] = cur->player;
          while (h2 < t2) { uint8 p = s_bq[h2++]; uint8 r = p / SB_BOMB_COLS, c = p % SB_BOMB_COLS;
              for (uint8 d = 0; d < 4; d++) { int nr = (int)r + sb_bomb_dr[d], nc = (int)c + sb_bomb_dc[d];
                  if (nr < 0 || nr >= SB_BOMB_ROWS || nc < 0 || nc >= SB_BOMB_COLS) continue;
                  if (s_bfs_vis[nr][nc] || is_wall((uint8)nr, (uint8)nc)) continue;
                  uint8 blk = 0;
                  if ((uint8)(nr * SB_BOMB_COLS + nc) == bp) blk = 1;
                  for (uint8 i = 0; i < other_nb && !blk; i++) if (other_boxes[i] == (uint8)(nr * SB_BOMB_COLS + nc)) blk = 1;
                  for (uint8 i = 0; i < nbo && !blk; i++) if (bombs[i] == (uint8)(nr * SB_BOMB_COLS + nc)) blk = 1;
                  if (blk) continue;
                  s_bfs_vis[nr][nc] = 1; s_bq[t2++] = (uint8)(nr * SB_BOMB_COLS + nc); } } }

        for (uint8 d = 0; d < 4; d++) {
            int ppr = (int)br - sb_bomb_dr[d], ppc = (int)bc - sb_bomb_dc[d];
            if (ppr < 0 || ppr >= SB_BOMB_ROWS || ppc < 0 || ppc >= SB_BOMB_COLS) continue;
            if (!s_bfs_vis[ppr][ppc]) continue;

            int nrr = (int)br + sb_bomb_dr[d], nrc = (int)bc + sb_bomb_dc[d];
            if (nrr < 0 || nrr >= SB_BOMB_ROWS || nrc < 0 || nrc >= SB_BOMB_COLS) continue;

            /* 撞墙 → 尝试用炸弹 */
            if (is_wall((uint8)nrr, (uint8)nrc)) {
                *need_bomb_wall = (uint8)(nrr * SB_BOMB_COLS + nrc);
                *need_bomb_dir = d;
                *final_r = cur->player / SB_BOMB_COLS;
                *final_c = cur->player % SB_BOMB_COLS;
                return 2;
            }

            uint8 np = (uint8)(nrr * SB_BOMB_COLS + nrc);
            uint8 blk = 0;
            for (uint8 i = 0; i < other_nb; i++) if (other_boxes[i] == np) { blk = 1; break; }
            for (uint8 i = 0; i < nbo; i++) if (bombs[i] == np) { blk = 1; break; }
            if (blk) continue;

            if (s_ss_count >= SB_BOMB_MAX_STATES) { *final_r = player / SB_BOMB_COLS; *final_c = player % SB_BOMB_COLS; return 1; }
            uint32 zob = s_zob_player[(uint8)(bp)] ^ s_zob_box[np];
            uint32 idx = (zob * 2654435761u) >> 14 & (SB_BOMB_HASH_SIZE - 1);
            for (;;) {
                if (s_ss_hash[idx] == 0) break;
                ss_state_t *es = &s_ss[s_ss_hash[idx] - 1];
                if (es->player == (uint8)(bp) && es->box == np) goto skip;
                idx = (idx + 1) & (SB_BOMB_HASH_SIZE - 1);
            }

            uint16 nh = manhattan(np, target);
            if (s_ss_count >= SB_BOMB_MAX_STATES) { *final_r = player / SB_BOMB_COLS; *final_c = player % SB_BOMB_COLS; return 1; }

            ss_state_t *next = &s_ss[s_ss_count];
            next->player = (uint8)(bp); next->box = np;
            next->parent = si; next->push_dir = d;
            next->g = cur->g + 1; next->h = nh;
            s_ss_hash[idx] = s_ss_count + 1;

            if (nh == 0) {
                /* 回溯 */
                uint16 path[SB_BOMB_MAX_MOVES], len = 0, idx2 = s_ss_count;
                while (idx2 != 0xFFFF && len < SB_BOMB_MAX_MOVES) {
                    if (s_ss[idx2].parent != 0xFFFF) path[len++] = idx2;
                    idx2 = s_ss[idx2].parent;
                }

                uint8 cur_r = player / SB_BOMB_COLS, cur_c = player % SB_BOMB_COLS;
                uint8 cb = box;

                for (int16 i = (int16)len - 1; i >= 0; i--) {
                    ss_state_t *s = &s_ss[path[i]];
                    uint8 dir = s->push_dir;
                    uint8 walk_to = (uint8)((int)cb - (int)sb_bomb_dr[dir] * SB_BOMB_COLS - (int)sb_bomb_dc[dir]);

                    uint8 walk_obs[SB_BOMB_MAX_BOXES + SB_BOMB_MAX_BOMBS]; uint8 walk_nb = 0;
                    for (uint8 j = 0; j < other_nb; j++) walk_obs[walk_nb++] = other_boxes[j];
                    walk_obs[walk_nb++] = cb;
                    for (uint8 j = 0; j < nbo; j++) walk_obs[walk_nb++] = bombs[j];

                    if (cur_r * SB_BOMB_COLS + cur_c != walk_to) {
                        uint8 wdirs[SB_BOMB_MAX_WALK]; uint8 wlen = 0;
                        if (bfs_walk(cur_r * SB_BOMB_COLS + cur_c, walk_to, walk_obs, walk_nb, NULL, 0, wdirs, &wlen) < 0) {
                            *final_r = cur_r; *final_c = cur_c; return 1;
                        }
                        for (uint8 a = 0; a < wlen; a++) {
                            if (s_solution.move_count >= SB_BOMB_MAX_WALK) { *final_r = cur_r; *final_c = cur_c; return 1; }
                            s_solution.moves[s_solution.move_count].direction = wdirs[a];
                            s_solution.moves[s_solution.move_count].move_type = SB_BOMB_MOVE_WALK;
                            s_solution.move_count++;
                            cur_r = (uint8)((int)cur_r + sb_bomb_dr[wdirs[a]]);
                            cur_c = (uint8)((int)cur_c + sb_bomb_dc[wdirs[a]]);
                        }
                    }

                    if (s_solution.move_count >= SB_BOMB_MAX_WALK) { *final_r = cur_r; *final_c = cur_c; return 1; }
                    s_solution.moves[s_solution.move_count].direction = dir;
                    s_solution.moves[s_solution.move_count].move_type = SB_BOMB_MOVE_PUSH;
                    s_solution.move_count++;
                    s_solution.push_count++;

                    cur_r = cb / SB_BOMB_COLS; cur_c = cb % SB_BOMB_COLS;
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
    *final_r = player / SB_BOMB_COLS; *final_c = player % SB_BOMB_COLS;
    return 1;
}

/* ============================================================
 * 公共API
 * ============================================================ */
void sokoban_bomb_solver_init(void)
{
    s_has_map = 0; s_init_nb = 0; s_init_nt = 0; s_init_nbo = 0;
    s_custom_match = 0;
    memset(&s_solution, 0, sizeof(s_solution));
}

uint8 sokoban_bomb_solver_load_map(const char *map_str)
{
    uint8 r, c, pf = 0;
    const char *p = map_str;
    s_init_nb = 0; s_init_nt = 0; s_init_nbo = 0;
    for (r = 0; r < SB_BOMB_ROWS; r++)
        for (c = 0; c < SB_BOMB_COLS; c++) {
            while (*p == '\n' || *p == '\r') p++;
            if (!*p) return 1;
            switch (*p) {
            case '#': s_grid[r][c] = CELL_WALL; break;
            case '$': s_grid[r][c] = CELL_EMPTY;
                      s_init_boxes[s_init_nb][0] = r; s_init_boxes[s_init_nb][1] = c; s_init_nb++; break;
            case '.': s_grid[r][c] = CELL_EMPTY;
                      s_init_targets[s_init_nt][0] = r; s_init_targets[s_init_nt][1] = c; s_init_nt++; break;
            case '*': s_grid[r][c] = CELL_EMPTY;
                      s_init_bombs[s_init_nbo][0] = r; s_init_bombs[s_init_nbo][1] = c; s_init_nbo++; break;
            case '@': s_grid[r][c] = CELL_EMPTY; s_init_pr = r; s_init_pc = c; pf = 1; break;
            case ' ': s_grid[r][c] = CELL_EMPTY; break;
            default:  s_grid[r][c] = CELL_EMPTY; break;
            }
            p++;
        }
    if (!pf) {
        /* 自动找玩家位置 */
        for (r = 1; r < SB_BOMB_ROWS - 1 && !pf; r++)
            for (c = 1; c < SB_BOMB_COLS - 1 && !pf; c++)
                if (s_grid[r][c] == CELL_EMPTY) {
                    uint8 oc = 0;
                    for (uint8 i = 0; i < s_init_nb; i++) if (s_init_boxes[i][0] == r && s_init_boxes[i][1] == c) { oc = 1; break; }
                    for (uint8 i = 0; i < s_init_nbo; i++) if (s_init_bombs[i][0] == r && s_init_bombs[i][1] == c) { oc = 1; break; }
                    if (!oc) { s_init_pr = r; s_init_pc = c; pf = 1; }
                }
    }
    if (!pf) return 1;
    if (s_init_nb > s_init_nt) s_init_nb = s_init_nt;
    if (s_init_nt > s_init_nb) s_init_nt = s_init_nb;
    s_has_map = 1;
    return 0;
}

void sokoban_bomb_solver_set_matching(const uint8 *match)
{
    if (!match) { s_custom_match = 0; return; }
    for (uint8 i = 0; i < s_init_nb; i++) s_match[i] = match[i];
    s_custom_match = 1;
}

const sb_bomb_solution_t* sokoban_bomb_solver_run(uint32 max_iterations)
{
    (void)max_iterations;
    memset(&s_solution, 0, sizeof(s_solution));
    if (!s_has_map) { s_solution.result_code = SB_BOMB_ERR_NO_MAP; return &s_solution; }

    if (!s_custom_match) compute_matching();

    uint8 player = s_init_pr * SB_BOMB_COLS + s_init_pc;
    uint8 cur_boxes[SB_BOMB_MAX_BOXES], cur_box_id[SB_BOMB_MAX_BOXES];
    uint8 cur_nb = s_init_nb;
    for (uint8 i = 0; i < s_init_nb; i++) {
        cur_boxes[i] = s_init_boxes[i][0] * SB_BOMB_COLS + s_init_boxes[i][1];
        cur_box_id[i] = i;
    }

    uint8 cur_bombs[SB_BOMB_MAX_BOMBS]; uint8 cur_nbo = s_init_nbo;
    for (uint8 i = 0; i < s_init_nbo; i++)
        cur_bombs[i] = s_init_bombs[i][0] * SB_BOMB_COLS + s_init_bombs[i][1];

    uint8 solved = 0;
    uint8 completed_player = player;
    uint16 completed_moves = 0, completed_pushes = 0, completed_bombs = 0;
    uint8 blocked_box[SB_BOMB_MAX_BOXES] = {0};
    uint8 bomb_modified_box[SB_BOMB_MAX_BOXES] = {0};
    uint8 tbits = (1 << s_init_nt) - 1;

    while (cur_nb > 0) {
        /* 找最近箱子 */
        uint8 best_i = 0xFF, best_tgt = 0xFF;
        uint16 best_cost = 0xFFFF;
        for (uint8 i = 0; i < cur_nb; i++) {
            if (blocked_box[cur_box_id[i]]) continue;
            if (s_custom_match && s_match[cur_box_id[i]] == 0xFF) continue;
            for (uint8 t = 0; t < s_init_nt; t++) {
                if (!(tbits & (1 << t))) continue;
                if (s_custom_match && s_match[cur_box_id[i]] != t) continue;
                uint16 d = manhattan(cur_boxes[i], s_init_targets[t][0] * SB_BOMB_COLS + s_init_targets[t][1]);
                if (d < best_cost) { best_cost = d; best_i = i; best_tgt = t; }
            }
        }
        if (best_i == 0xFF) break;

        if (best_cost == 0) {
            uart_protocol_printf("[BOMB] box@%d already on tgt\r\n", cur_boxes[best_i]);
            for (uint8 j = best_i; j < cur_nb - 1; j++) {
                cur_boxes[j] = cur_boxes[j + 1];
                cur_box_id[j] = cur_box_id[j + 1];
            }
            cur_nb--;
            tbits &= ~(1 << best_tgt); solved++;
            completed_player = player;
            completed_moves = s_solution.move_count;
            completed_pushes = s_solution.push_count;
            completed_bombs = s_solution.bomb_count;
            continue;
        }

        uint8 other_boxes[SB_BOMB_MAX_BOXES]; uint8 other_nb = 0;
        for (uint8 j = 0; j < cur_nb; j++) if (j != best_i) other_boxes[other_nb++] = cur_boxes[j];

        uint8 tgt_pos = s_init_targets[best_tgt][0] * SB_BOMB_COLS + s_init_targets[best_tgt][1];
        uart_protocol_printf("[BOMB] box(%d,%d)->tgt(%d,%d) cost=%d\r\n",
                             cur_boxes[best_i] / SB_BOMB_COLS + 1, cur_boxes[best_i] % SB_BOMB_COLS + 1,
                             tgt_pos / SB_BOMB_COLS + 1, tgt_pos % SB_BOMB_COLS + 1, best_cost);

        uint8 final_r, final_c;
        uint8 need_bomb_wall, need_bomb_dir;
        uint8 ret = solve_single_box(player, cur_boxes[best_i], tgt_pos,
                                     other_boxes, other_nb, cur_bombs, cur_nbo,
                                     &final_r, &final_c, &need_bomb_wall, &need_bomb_dir);

        if (ret == 2) {
            /* 需要炸弹 */
            uart_protocol_printf("[BOMB] need bomb wall(%d,%d)\r\n",
                                 need_bomb_wall / SB_BOMB_COLS + 1, need_bomb_wall % SB_BOMB_COLS + 1);
            uint8 new_player;
            if (try_bomb_wall(need_bomb_wall, need_bomb_dir, other_boxes, other_nb,
                              cur_bombs, &cur_nbo, player, &new_player) == 0) {
                /* 炸弹成功, 重新求解当前箱子 */
                player = new_player;
                /* 记录炸弹操作 */
                if (s_solution.move_count < SB_BOMB_MAX_WALK) {
                    s_solution.moves[s_solution.move_count].direction = need_bomb_dir;
                    s_solution.moves[s_solution.move_count].move_type = SB_BOMB_MOVE_BOMB;
                    s_solution.move_count++;
                    s_solution.bomb_count++;
                }
                bomb_modified_box[cur_box_id[best_i]] = 1;
                uart_protocol_printf("[BOMB] bomb OK, resolve box\r\n");
                continue; /* 重新求解 */
            } else {
                if (bomb_modified_box[cur_box_id[best_i]])
                {
                    /* 已经改写地图/消耗炸弹，无法安全回滚求解状态。 */
                    s_solution.move_count = completed_moves;
                    s_solution.push_count = completed_pushes;
                    s_solution.bomb_count = completed_bombs;
                    player = completed_player;
                    s_final_pr = player / SB_BOMB_COLS;
                    s_final_pc = player % SB_BOMB_COLS;
                    s_solution.result_code = (solved > 0) ? SB_BOMB_PARTIAL : SB_BOMB_ERR_UNSOLVABLE;
                    return &s_solution;
                }
                blocked_box[cur_box_id[best_i]] = 1;
                uart_protocol_printf("[BOMB] skip blocked box id=%d\r\n", cur_box_id[best_i]);
                continue;
            }
        }

        if (ret) {
            if (bomb_modified_box[cur_box_id[best_i]])
            {
                s_solution.move_count = completed_moves;
                s_solution.push_count = completed_pushes;
                s_solution.bomb_count = completed_bombs;
                player = completed_player;
                s_final_pr = player / SB_BOMB_COLS;
                s_final_pc = player % SB_BOMB_COLS;
                s_solution.result_code = (solved > 0) ? SB_BOMB_PARTIAL : SB_BOMB_ERR_UNSOLVABLE;
                return &s_solution;
            }
            blocked_box[cur_box_id[best_i]] = 1;
            uart_protocol_printf("[BOMB] skip unsolved box id=%d\r\n", cur_box_id[best_i]);
            continue;
        }

        player = final_r * SB_BOMB_COLS + final_c;
        for (uint8 j = best_i; j < cur_nb - 1; j++) {
            cur_boxes[j] = cur_boxes[j + 1];
            cur_box_id[j] = cur_box_id[j + 1];
        }
        cur_nb--;
        tbits &= ~(1 << best_tgt); solved++;
        completed_player = player;
        completed_moves = s_solution.move_count;
        completed_pushes = s_solution.push_count;
        completed_bombs = s_solution.bomb_count;
    }

    s_solution.result_code = (solved == s_init_nb) ? SB_BOMB_OK
                             : (solved > 0 ? SB_BOMB_PARTIAL : SB_BOMB_ERR_UNSOLVABLE);
    s_final_pr = player / SB_BOMB_COLS;
    s_final_pc = player % SB_BOMB_COLS;
    uart_protocol_printf("[BOMB] Done %d/%d, %d steps, %d bombs, result=%d\r\n",
                         solved, s_init_nb, s_solution.move_count, s_solution.bomb_count,
                         s_solution.result_code);
    return &s_solution;
}

void sokoban_bomb_solver_get_final_pos(uint8 *row, uint8 *col)
{
    if (row) *row = s_final_pr;
    if (col) *col = s_final_pc;
}

void sokoban_bomb_solver_print_map(void)
{
    uart_protocol_printf("\r\n[BOMB MAP]\r\n");
    for (uint8 r = 0; r < SB_BOMB_ROWS; r++) {
        char line[SB_BOMB_COLS + 3];
        for (uint8 c = 0; c < SB_BOMB_COLS; c++) {
            if (r == s_init_pr && c == s_init_pc) { line[c] = '@'; continue; }
            uint8 ib = 0, it = 0, ibomb = 0;
            for (uint8 i = 0; i < s_init_nb; i++) if (s_init_boxes[i][0] == r && s_init_boxes[i][1] == c) { ib = 1; break; }
            for (uint8 i = 0; i < s_init_nt; i++) if (s_init_targets[i][0] == r && s_init_targets[i][1] == c) { it = 1; break; }
            for (uint8 i = 0; i < s_init_nbo; i++) if (s_init_bombs[i][0] == r && s_init_bombs[i][1] == c) { ibomb = 1; break; }
            line[c] = (ib && it) ? '*' : ib ? '$' : ibomb ? 'B' : it ? '.' : s_grid[r][c] == CELL_WALL ? '#' : '-';
        }
        line[SB_BOMB_COLS] = '\r'; line[SB_BOMB_COLS + 1] = '\n'; line[SB_BOMB_COLS + 2] = '\0';
        uart_protocol_send_string(line);
    }
    uart_protocol_printf("B:%d T:%d Bombs:%d\r\n", s_init_nb, s_init_nt, s_init_nbo);
}

void sokoban_bomb_solver_print_solution(const sb_bomb_solution_t *sol)
{
    static const char *dn[] = { "UP", "DOWN", "LEFT", "RIGHT" };
    static const char *mt[] = { "WALK", "PUSH", "BOMB" };
    if (!sol || (sol->result_code != SB_BOMB_OK && sol->result_code != SB_BOMB_PARTIAL)) {
        uart_protocol_printf("[BOMB SOL] fail %d\r\n", sol ? sol->result_code : 0);
        return;
    }
    uart_protocol_printf("\r\n===== %s BOMB SOLUTION =====\r\n",
                         sol->result_code == SB_BOMB_PARTIAL ? "PARTIAL" : "FULL");
    uart_protocol_printf("Pushes:%d Bombs:%d Total:%d\r\n", sol->push_count, sol->bomb_count, sol->move_count);
    for (uint16 i = 0; i < sol->move_count; i++) {
        uart_protocol_printf(" %3d: %s %s\r\n", i + 1, mt[sol->moves[i].move_type], dn[sol->moves[i].direction]);
    }
    uart_protocol_printf("=========================\r\n\r\n");
}
