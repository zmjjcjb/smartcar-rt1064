"""
推箱子执行仿真器
功能: A*求解推箱子 → BFS规划走路路径 → 生成完整执行序列 → Pygame可视化
用法: python sokoban_executor.py [map_file.txt]
"""

import pygame
import heapq
import sys
import os
import time
from collections import deque
from enum import IntEnum

# ============================================================
# 常量
# ============================================================
ROWS, COLS = 12, 16
CELL_EMPTY, CELL_WALL = 0, 1
DIR_UP, DIR_DOWN, DIR_LEFT, DIR_RIGHT = 0, 1, 2, 3
DR = [-1, 1, 0, 0]
DC = [0, 0, -1, 1]
DIR_NAME = ["UP", "DOWN", "LEFT", "RIGHT"]
DIR_ARROW = ["↑", "↓", "←", "→"]

TILE_SIZE = 48
MARGIN = 20
INFO_HEIGHT = 120

# 颜色
C_BG = (30, 30, 30)
C_WALL = (80, 80, 80)
C_EMPTY = (200, 200, 200)
C_TARGET = (220, 180, 255)
C_BOX = (255, 200, 50)
C_BOX_DONE = (100, 220, 100)
C_CAR = (50, 150, 255)
C_PATH = (180, 220, 255)
C_ARROW = (200, 50, 50)
C_TEXT = (255, 255, 255)
C_STEP_BG = (40, 40, 50)


class ExecType(IntEnum):
    WALK = 0
    PUSH = 1


class SokobanExecutor:
    """推箱子求解 + 执行仿真"""

    def __init__(self):
        self.grid = [[CELL_EMPTY] * COLS for _ in range(ROWS)]
        self.targets = []
        self.target_mask = [[False] * COLS for _ in range(ROWS)]
        self.dead_square = [[False] * COLS for _ in range(ROWS)]
        self.init_boxes = []
        self.init_pr, self.init_pc = 0, 0

    # ============================================================
    # 地图加载
    # ============================================================
    def load_map(self, map_str):
        """加载地图字符串 (标准推箱子格式)"""
        pf = False
        self.targets = []
        self.init_boxes = []
        idx = 0
        for r in range(ROWS):
            for c in range(COLS):
                while idx < len(map_str) and map_str[idx] in '\n\r':
                    idx += 1
                if idx >= len(map_str):
                    return False
                ch = map_str[idx]
                if ch == '#':
                    self.grid[r][c] = CELL_WALL
                elif ch == '$':
                    self.grid[r][c] = CELL_EMPTY
                    self.init_boxes.append((r, c))
                elif ch == '.':
                    self.grid[r][c] = CELL_EMPTY
                    self.targets.append((r, c))
                elif ch == '*':
                    self.grid[r][c] = CELL_EMPTY
                    self.init_boxes.append((r, c))
                    self.targets.append((r, c))
                elif ch == '@':
                    self.grid[r][c] = CELL_EMPTY
                    self.init_pr, self.init_pc = r, c
                    pf = True
                elif ch == '+':
                    self.grid[r][c] = CELL_EMPTY
                    self.targets.append((r, c))
                    self.init_pr, self.init_pc = r, c
                    pf = True
                else:
                    self.grid[r][c] = CELL_EMPTY
                idx += 1

        if not pf:
            for r in range(1, ROWS - 1):
                for c in range(1, COLS - 1):
                    if self.grid[r][c] == CELL_EMPTY and (r, c) not in self.init_boxes:
                        self.init_pr, self.init_pc = r, c
                        pf = True
                        break
                if pf:
                    break

        nb = len(self.init_boxes)
        nt = len(self.targets)
        if nb == 0 or nb > 4:
            return False
        if nb > nt:
            self.init_boxes = self.init_boxes[:nt]
        if nt > nb:
            self.targets = self.targets[:nb]

        self.target_mask = [[False] * COLS for _ in range(ROWS)]
        for tr, tc in self.targets:
            self.target_mask[tr][tc] = True
        self._compute_dead_squares()
        return True

    def load_map_file(self, path):
        """从文件加载地图"""
        with open(path, 'r', encoding='utf-8') as f:
            lines = f.readlines()
        map_str = ''
        for line in lines:
            line = line.strip()
            if line and line[0] in '#-$.@*+':
                map_str += line
        return self.load_map(map_str)

    # ============================================================
    # 死格计算
    # ============================================================
    def _compute_dead_squares(self):
        self.dead_square = [[True] * COLS for _ in range(ROWS)]
        for r in range(ROWS):
            for c in range(COLS):
                if self.grid[r][c] == CELL_WALL:
                    self.dead_square[r][c] = False
        for tr, tc in self.targets:
            self.dead_square[tr][tc] = False
            q = deque([(tr, tc)])
            while q:
                r, c = q.popleft()
                for d in range(4):
                    nr, nc = r + DR[d], c + DC[d]
                    if 0 <= nr < ROWS and 0 <= nc < COLS:
                        if self.grid[nr][nc] != CELL_WALL and self.dead_square[nr][nc]:
                            self.dead_square[nr][nc] = False
                            q.append((nr, nc))

    def _is_wall(self, r, c):
        return r < 0 or r >= ROWS or c < 0 or c >= COLS or self.grid[r][c] == CELL_WALL

    def _is_corner_dead(self, r, c):
        if self.target_mask[r][c]:
            return False
        return (self._is_wall(r - 1, c) or self._is_wall(r + 1, c)) and \
               (self._is_wall(r, c - 1) or self._is_wall(r, c + 1))

    # ============================================================
    # A* 推箱子求解器 (push-only)
    # ============================================================
    def solve(self, max_iter=500000):
        """A*求解, 箱子推到目的地后消失, 返回动作序列"""
        init_boxes = sorted(self.init_boxes)
        init_targets = sorted(self.targets)
        init_state = (self.init_pr, self.init_pc, tuple(init_boxes), tuple(init_targets))

        if not init_boxes:
            return []
        h = self._heuristic(init_state)
        if h == 0xFFFF:
            return None
        if h == 0:
            return []

        open_list = [(h, 0, init_state)]
        visited = {init_state: (None, None)}

        iter_count = 0
        while open_list and iter_count < max_iter:
            iter_count += 1
            f, g, state = heapq.heappop(open_list)
            pr, pc, boxes, tgts = state

            for bi in range(len(boxes)):
                for d in range(4):
                    push_r, push_c = boxes[bi]
                    player_r = push_r - DR[d]
                    player_c = push_c - DC[d]
                    if not (0 <= player_r < ROWS and 0 <= player_c < COLS):
                        continue
                    new_r = push_r + DR[d]
                    new_c = push_c + DC[d]
                    if not (0 <= new_r < ROWS and 0 <= new_c < COLS):
                        continue
                    if self._is_wall(new_r, new_c):
                        continue
                    if any(b == (new_r, new_c) for b in boxes):
                        continue
                    if not self._can_reach(pr, pc, player_r, player_c, boxes):
                        continue

                    new_box = (new_r, new_c)
                    hit_target = new_box in tgts

                    if hit_target:
                        new_boxes = list(boxes)
                        new_boxes.pop(bi)
                        new_boxes.sort()
                        new_targets = [t for t in tgts if t != new_box]
                        new_targets.sort()
                    else:
                        if self._is_corner_dead(new_r, new_c):
                            continue
                        if self.dead_square[new_r][new_c]:
                            continue
                        new_boxes = list(boxes)
                        new_boxes[bi] = new_box
                        new_boxes.sort()
                        new_targets = list(tgts)

                    new_state = (player_r, player_c, tuple(new_boxes), tuple(new_targets))
                    if new_state in visited:
                        continue

                    new_h = self._heuristic(new_state)
                    if new_h == 0xFFFF:
                        continue

                    visited[new_state] = (state, (push_r, push_c, d))

                    if new_h == 0:
                        return self._reconstruct_actions(visited, new_state)

                    new_g = g + 1
                    heapq.heappush(open_list, (new_g + new_h, new_g, new_state))

        return None

    def _reconstruct_actions(self, visited, final_state):
        actions = []
        s = final_state
        while visited[s][0] is not None:
            parent, action = visited[s]
            actions.append(action)
            s = parent
        actions.reverse()
        return actions

    def _heuristic(self, state):
        pr, pc, boxes, tgts = state
        if not boxes:
            return 0
        if not tgts:
            return 0xFFFF
        for br, bc in boxes:
            if self._is_corner_dead(br, bc) and (br, bc) not in tgts:
                return 0xFFFF
        return self._hungarian(boxes, tgts)

    def _hungarian(self, boxes, tgts):
        n = len(boxes)
        m = len(tgts)
        if n != m:
            return 0xFFFF
        dist = [[0] * n for _ in range(n)]
        for i in range(n):
            for j in range(n):
                dist[i][j] = abs(boxes[i][0] - tgts[j][0]) + \
                             abs(boxes[i][1] - tgts[j][1])
        full = (1 << n) - 1
        dp = [0xFFFF] * (full + 1)
        dp[0] = 0
        for mask in range(1, full + 1):
            bi = bin(mask).count('1') - 1
            for j in range(n):
                if mask & (1 << j):
                    prev = dp[mask ^ (1 << j)]
                    if prev != 0xFFFF:
                        dp[mask] = min(dp[mask], prev + dist[bi][j])
        return dp[full]

    def _can_reach(self, sr, sc, tr, tc, boxes):
        if sr == tr and sc == tc:
            return True
        if self._is_wall(tr, tc):
            return False
        box_set = set(boxes)
        if (tr, tc) in box_set:
            return False
        visited = set()
        q = deque([(sr, sc)])
        visited.add((sr, sc))
        while q:
            r, c = q.popleft()
            for d in range(4):
                nr, nc = r + DR[d], c + DC[d]
                if nr == tr and nc == tc:
                    return True
                if 0 <= nr < ROWS and 0 <= nc < COLS:
                    if (nr, nc) not in visited and (nr, nc) not in box_set:
                        if self.grid[nr][nc] != CELL_WALL:
                            visited.add((nr, nc))
                            q.append((nr, nc))
        return False

    # ============================================================
    # BFS 路径规划 (走路)
    # ============================================================
    def find_walk_path(self, sr, sc, tr, tc, boxes):
        """BFS找从(sr,sc)到(tr,tc)的最短走路路径, 返回方向列表"""
        if sr == tr and sc == tc:
            return []
        box_set = set(boxes)
        if (tr, tc) in box_set:
            return None
        visited = {(sr, sc): None}
        q = deque([(sr, sc)])
        while q:
            r, c = q.popleft()
            for d in range(4):
                nr, nc = r + DR[d], c + DC[d]
                if nr == tr and nc == tc:
                    path = [d]
                    cur = (r, c)
                    while visited[cur] is not None:
                        prev_d, prev = visited[cur]
                        path.append(prev_d)
                        cur = prev
                    path.reverse()
                    return path
                if 0 <= nr < ROWS and 0 <= nc < COLS:
                    if (nr, nc) not in visited and (nr, nc) not in box_set:
                        if self.grid[nr][nc] != CELL_WALL:
                            visited[(nr, nc)] = (d, (r, c))
                            q.append((nr, nc))
        return None

    # ============================================================
    # 生成完整执行序列
    # ============================================================
    def generate_execution(self, actions):
        """把动作序列转换成完整执行序列 (走路+推箱), 箱子到目的地后消失"""
        if actions is None:
            return None
        if not actions:
            return []

        pr, pc = self.init_pr, self.init_pc
        boxes = sorted(self.init_boxes)
        targets = set(self.targets)
        execution = []

        for push_r, push_c, d in actions:
            player_r = push_r - DR[d]
            player_c = push_c - DC[d]

            walk_path = self.find_walk_path(pr, pc, player_r, player_c, boxes)
            if walk_path is None:
                return None
            for wd in walk_path:
                execution.append((ExecType.WALK, wd))

            execution.append((ExecType.PUSH, d))
            pr, pc = push_r, push_c
            new_r, new_c = push_r + DR[d], push_c + DC[d]
            for bi, b in enumerate(boxes):
                if b == (push_r, push_c):
                    if (new_r, new_c) in targets:
                        boxes.pop(bi)
                        targets.discard((new_r, new_c))
                    else:
                        boxes[bi] = (new_r, new_c)
                    break

        return execution

    # ============================================================
    # 打印地图
    # ============================================================
    def print_map(self, boxes=None, pr=None, pc=None):
        if boxes is None:
            boxes = self.init_boxes
        if pr is None:
            pr = self.init_pr
        if pc is None:
            pc = self.init_pc
        box_set = set(boxes)
        for r in range(ROWS):
            line = ''
            for c in range(COLS):
                if r == pr and c == pc:
                    line += '@'
                elif (r, c) in box_set:
                    line += '*' if self.target_mask[r][c] else '$'
                elif self.target_mask[r][c]:
                    line += '.'
                elif self.grid[r][c] == CELL_WALL:
                    line += '#'
                else:
                    line += '-'
            print(line)


# ============================================================
# Pygame 可视化
# ============================================================
class SokobanVisualizer:
    def __init__(self, executor):
        self.exe = executor
        self.screen_w = COLS * TILE_SIZE + 2 * MARGIN
        self.screen_h = ROWS * TILE_SIZE + 2 * MARGIN + INFO_HEIGHT
        pygame.init()
        self.screen = pygame.display.set_mode((self.screen_w, self.screen_h))
        pygame.display.set_caption("推箱子执行仿真")
        try:
            self.font = pygame.font.SysFont("microsoftyahei", 16)
            self.font_big = pygame.font.SysFont("microsoftyahei", 22, bold=True)
        except Exception:
            self.font = pygame.font.Font(None, 20)
            self.font_big = pygame.font.Font(None, 28)
        self.clock = pygame.time.Clock()

    def draw(self, boxes, pr, pc, targets, execution, step_idx, walk_path, status_msg):
        self.screen.fill(C_BG)
        box_set = set(boxes)

        ox, oy = MARGIN, MARGIN
        for r in range(ROWS):
            for c in range(COLS):
                rect = pygame.Rect(ox + c * TILE_SIZE, oy + r * TILE_SIZE,
                                   TILE_SIZE - 1, TILE_SIZE - 1)
                if self.exe.grid[r][c] == CELL_WALL:
                    pygame.draw.rect(self.screen, C_WALL, rect)
                else:
                    pygame.draw.rect(self.screen, C_EMPTY, rect)
                    if (r, c) in targets:
                        inner = rect.inflate(-12, -12)
                        pygame.draw.rect(self.screen, C_TARGET, inner, 3)

        # 走路路径
        if walk_path:
            cur_r, cur_c = pr, pc
            for d in walk_path:
                cur_r += DR[d]
                cur_c += DC[d]
                center = (ox + cur_c * TILE_SIZE + TILE_SIZE // 2,
                          oy + cur_r * TILE_SIZE + TILE_SIZE // 2)
                pygame.draw.circle(self.screen, C_PATH, center, 6)

        for b in boxes:
            rect = pygame.Rect(ox + b[1] * TILE_SIZE + 3,
                               oy + b[0] * TILE_SIZE + 3,
                               TILE_SIZE - 7, TILE_SIZE - 7)
            pygame.draw.rect(self.screen, C_BOX, rect, border_radius=4)

        car_cx = ox + pc * TILE_SIZE + TILE_SIZE // 2
        car_cy = oy + pr * TILE_SIZE + TILE_SIZE // 2
        pygame.draw.circle(self.screen, C_CAR, (car_cx, car_cy), TILE_SIZE // 3)

        # 信息面板
        iy = oy + ROWS * TILE_SIZE + 10
        total_init = len(self.exe.init_boxes)
        solved = total_init - len(boxes)
        texts = [
            f"步数: {step_idx}/{len(execution) if execution else 0}",
            f"剩余箱子: {len(boxes)}  剩余目标: {len(targets)}",
            f"已完成: {solved}/{total_init}",
        ]
        if status_msg:
            texts.append(status_msg)
        for i, t in enumerate(texts):
            surf = self.font.render(t, True, C_TEXT)
            self.screen.blit(surf, (MARGIN, iy + i * 22))

        # 当前步骤信息
        if execution and 0 <= step_idx < len(execution):
            step = execution[step_idx]
            if step[0] == ExecType.WALK:
                step_text = f"[{step_idx}] 走路 {DIR_NAME[step[1]]} {DIR_ARROW[step[1]]}"
            else:
                step_text = f"[{step_idx}] 推箱 {DIR_NAME[step[1]]} {DIR_ARROW[step[1]]}"
            surf = self.font_big.render(step_text, True, C_ARROW)
            self.screen.blit(surf, (MARGIN + 300, iy))

        pygame.display.flip()

    def run(self, execution, delay=300):
        """逐步执行并可视化"""
        if execution is None:
            print("无解!")
            return
        if not execution:
            print("无需移动!")
            return

        pr, pc = self.exe.init_pr, self.exe.init_pc
        boxes = list(self.exe.init_boxes)
        targets = set(self.exe.targets)
        step_idx = 0
        running = True
        paused = False
        status = f"共 {len(execution)} 步"

        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_SPACE:
                        paused = not paused
                    elif event.key == pygame.K_RIGHT:
                        step_idx = min(step_idx + 1, len(execution))
                    elif event.key == pygame.K_LEFT:
                        step_idx = max(step_idx - 1, 0)
                    elif event.key == pygame.K_r:
                        pr, pc = self.exe.init_pr, self.exe.init_pc
                        boxes = list(self.exe.init_boxes)
                        targets = set(self.exe.targets)
                        step_idx = 0
                        status = "已重置"

            # 自动播放
            if not paused and step_idx < len(execution):
                step = execution[step_idx]
                if step[0] == ExecType.WALK:
                    d = step[1]
                    pr += DR[d]
                    pc += DC[d]
                else:
                    d = step[1]
                    box_r, box_c = pr + DR[d], pc + DC[d]
                    new_box_r, new_box_c = box_r + DR[d], box_c + DC[d]
                    for bi, b in enumerate(boxes):
                        if b == (box_r, box_c):
                            if (new_box_r, new_box_c) in targets:
                                boxes.pop(bi)
                                targets.discard((new_box_r, new_box_c))
                            else:
                                boxes[bi] = (new_box_r, new_box_c)
                            break
                    pr, pc = box_r, box_c
                step_idx += 1
                status = f"执行中... {'暂停' if paused else '播放'}"
                if step_idx >= len(execution):
                    status = "完成! 按R重置"

            walk_path = []
            if step_idx < len(execution) and execution[step_idx][0] == ExecType.WALK:
                i = step_idx
                while i < len(execution) and execution[i][0] == ExecType.WALK:
                    walk_path.append(execution[i][1])
                    i += 1

            self.draw(boxes, pr, pc, targets, execution, step_idx, walk_path, status)
            self.clock.tick(1000 // delay if delay > 0 else 30)

        pygame.quit()


# ============================================================
# 主程序
# ============================================================
def main():
    # 默认测试地图
    default_map = (
        "################"
                    "#-#---#--#----.#"
                    "#---#--#-####--#"
                    "#--###-#-#-----#"
                    "#-.#-#-#.#--#--#"
                    "#@-#-#---------#"
                    "#--#---$---##--#"
                    "#-----------#--#"
                    "#--$-#-----$---#"
                    "#-$--#--#####--#"
                    "#----#.--------#"
                    "################"
    )

    exe = SokobanExecutor()

    if len(sys.argv) > 1 and os.path.exists(sys.argv[1]):
        print(f"加载地图文件: {sys.argv[1]}")
        if not exe.load_map_file(sys.argv[1]):
            print("地图加载失败!")
            return
    else:
        print("使用默认测试地图")
        if not exe.load_map(default_map):
            print("地图加载失败!")
            return

    print("\n=== 地图 ===")
    exe.print_map()
    print(f"\n箱子: {len(exe.init_boxes)}  目标: {len(exe.targets)}")

    print("\nA* 求解中...")
    t0 = time.time()
    actions = exe.solve(500000)
    t1 = time.time()
    print(f"求解耗时: {(t1-t0)*1000:.1f} ms")

    if actions is None:
        print("无解!")
        return

    print(f"推箱次数: {len(actions)}")

    print("\n生成执行序列...")
    execution = exe.generate_execution(actions)
    if execution is None:
        print("执行序列生成失败 (路径不通)!")
        return

    walk_count = sum(1 for e in execution if e[0] == ExecType.WALK)
    push_count = sum(1 for e in execution if e[0] == ExecType.PUSH)
    print(f"走路: {walk_count} 步, 推箱: {push_count} 次, 总计: {len(execution)} 步")

    print("\n启动可视化... (空格=暂停, 左右=步进, R=重置)")
    vis = SokobanVisualizer(exe)
    vis.run(execution, delay=200)


if __name__ == '__main__':
    main()
