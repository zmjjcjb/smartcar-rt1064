# -*- coding: utf-8 -*-
"""
智能车竞赛 - 自动推箱子快速版
优化A*算法，优先减少推动次数
"""
import pygame
import heapq
import time
from enum import Enum
import os

class TileType(Enum):
    WALL = '#'
    EMPTY = '-'
    BOX = '$'
    TARGET = '.'
    BOX_ON_TARGET = '*'
    PLAYER = '@'
    PLAYER_ON_TARGET = '+'

class Direction(Enum):
    UP = (0, -1)
    DOWN = (0, 1)
    LEFT = (-1, 0)
    RIGHT = (1, 0)

class MapParser:
    @staticmethod
    def parse_map_file(file_path):
        if not os.path.exists(file_path):
            raise FileNotFoundError(f"地图文件不存在: {file_path}")

        with open(file_path, 'r', encoding='utf-8') as f:
            lines = f.readlines()

        map_data = []
        has_player = False

        for line in lines:
            line = line.strip()
            if line and line.startswith('#'):
                map_row = []
                for char in line:
                    if char == '#':
                        map_row.append(TileType.WALL)
                    elif char == '-':
                        map_row.append(TileType.EMPTY)
                    elif char == '$':
                        map_row.append(TileType.BOX)
                    elif char == '.':
                        map_row.append(TileType.TARGET)
                    elif char == '*':
                        map_row.append(TileType.BOX_ON_TARGET)
                    elif char == '@':
                        map_row.append(TileType.PLAYER)
                        has_player = True
                    elif char == '+':
                        map_row.append(TileType.PLAYER_ON_TARGET)
                        has_player = True
                    else:
                        map_row.append(TileType.EMPTY)
                map_data.append(map_row)

        # 自动放置玩家
        if not has_player:
            for y, row in enumerate(map_data):
                for x, tile in enumerate(row):
                    if tile == TileType.EMPTY:
                        map_data[y][x] = TileType.PLAYER
                        return map_data
        return map_data

class SokobanGame:
    def __init__(self, map_data, tile_size=40):
        self.tile_size = tile_size
        self.map_data = [row[:] for row in map_data]
        self.original_map_data = [row[:] for row in map_data]
        self.player_pos = self.find_player()
        self.player_direction = Direction.DOWN
        self.targets = self.find_targets()

        self.moves = 0
        self.pushes = 0
        self.time_elapsed = 0
        self.start_time = None
        self.solved = False

        # 自动求解
        self.auto_solving = False
        self.solution_path = []
        self.current_step = 0

    def find_player(self):
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.PLAYER, TileType.PLAYER_ON_TARGET]:
                    return (x, y)
        return None

    def find_boxes(self):
        boxes = []
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
                    boxes.append((x, y))
        return boxes

    def find_targets(self):
        targets = []
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.TARGET, TileType.BOX_ON_TARGET, TileType.PLAYER_ON_TARGET]:
                    targets.append((x, y))
        return targets

    def is_valid_move(self, pos):
        x, y = pos
        if x < 0 or x >= len(self.map_data[0]) or y < 0 or y >= len(self.map_data):
            return False
        return self.map_data[y][x] != TileType.WALL

    def move_player(self, direction):
        if self.solved:
            return False

        if self.start_time is None:
            self.start_time = time.time()

        self.player_direction = direction
        dx, dy = direction.value
        new_x = self.player_pos[0] + dx
        new_y = self.player_pos[1] + dy
        new_pos = (new_x, new_y)

        if not self.is_valid_move(new_pos):
            return False

        target_tile = self.map_data[new_y][new_x]

        if target_tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
            return self.push_box(new_pos, direction)

        self.update_map_for_move(self.player_pos, new_pos)
        self.player_pos = new_pos
        self.moves += 1
        return True

    def push_box(self, box_pos, direction):
        dx, dy = direction.value
        box_new_x = box_pos[0] + dx
        box_new_y = box_pos[1] + dy
        box_new_pos = (box_new_x, box_new_y)

        if not self.is_valid_move(box_new_pos):
            return False

        if self.map_data[box_new_y][box_new_x] in [TileType.BOX, TileType.BOX_ON_TARGET]:
            return False

        self.update_map_for_box_move(box_pos, box_new_pos)
        self.update_map_for_move(self.player_pos, box_pos)
        self.player_pos = box_pos
        self.moves += 1
        self.pushes += 1

        self.check_solved()
        return True

    def update_map_for_move(self, from_pos, to_pos):
        from_tile = self.map_data[from_pos[1]][from_pos[0]]
        to_tile = self.map_data[to_pos[1]][to_pos[0]]

        if from_tile == TileType.PLAYER_ON_TARGET:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.TARGET
        else:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.EMPTY

        if to_tile == TileType.TARGET:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.PLAYER_ON_TARGET
        else:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.PLAYER

    def update_map_for_box_move(self, from_pos, to_pos):
        from_tile = self.map_data[from_pos[1]][from_pos[0]]
        to_tile = self.map_data[to_pos[1]][to_pos[0]]

        if from_tile == TileType.BOX_ON_TARGET:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.TARGET
        else:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.EMPTY

        if to_tile == TileType.TARGET:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.BOX_ON_TARGET
        else:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.BOX

    def check_solved(self):
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile == TileType.TARGET:
                    return False
                if tile == TileType.BOX:
                    return False
        self.solved = True
        self.time_elapsed = time.time() - self.start_time
        return True

    def is_solved(self):
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile == TileType.TARGET or tile == TileType.BOX:
                    return False
        return True

    def get_state(self):
        boxes = tuple(sorted(self.find_boxes()))
        return (self.player_pos, boxes)

    def get_hashable_state(self):
        player_x, player_y = self.player_pos
        boxes = tuple(sorted(self.find_boxes()))
        return (player_x, player_y, boxes)

    def reset_game(self):
        self.map_data = [row[:] for row in self.original_map_data]
        self.player_pos = self.find_player()
        self.player_direction = Direction.DOWN
        self.moves = 0
        self.pushes = 0
        self.time_elapsed = 0
        self.start_time = None
        self.solved = False
        self.auto_solving = False
        self.solution_path = []
        self.current_step = 0

class FastAStarSolver:
    """快速A*求解器 - 优化启发式函数减少步数"""

    def __init__(self, game):
        self.game = game
        self.targets = game.targets

    def solve(self):
        """使用优化的A*算法求解"""
        print("开始快速A*算法求解...")
        start_state = self.game.get_state()
        start_hash = self.game.get_hashable_state()

        # 优先队列: (f_score, push_count, move_count, state, path)
        open_set = []
        heapq.heappush(open_set, (0, 0, 0, start_state, []))

        # 记录已访问状态
        closed_set = {start_hash: (0, 0)}  # (push_count, move_count)

        max_iterations = 500000
        iterations = 0
        best_solution = None
        best_push_count = float('inf')

        while open_set and iterations < max_iterations:
            iterations += 1
            f_score, push_count, move_count, current_state, path = heapq.heappop(open_set)

            # 检查是否解决
            if self._is_state_solved(current_state):
                if push_count < best_push_count:
                    best_push_count = push_count
                    best_solution = path + [current_state]
                    print(f"找到更好的解决方案！推动次数: {push_count}, 总步数: {len(path)+1}")
                continue

            # 如果已经找到更好的解，跳过
            if push_count >= best_push_count:
                continue

            # 扩展所有可能的移动
            for direction in Direction:
                new_state, is_push = self._apply_move(current_state, direction)
                if new_state:
                    new_hash = self._get_state_hash(new_state)
                    new_push_count = push_count + (1 if is_push else 0)
                    new_move_count = move_count + 1

                    # 如果新状态未被访问或找到更优路径
                    if new_hash not in closed_set:
                        should_add = True
                    else:
                        old_push, old_move = closed_set[new_hash]
                        # 优先比较推动次数，然后比较移动次数
                        if new_push_count < old_push or (new_push_count == old_push and new_move_count < old_move):
                            should_add = True
                        else:
                            should_add = False

                    if should_add:
                        closed_set[new_hash] = (new_push_count, new_move_count)
                        h_score = self._heuristic(new_state)
                        # f = 推动次数 * 10 + 启发式 + 移动次数 * 0.1
                        f_score = new_push_count * 10 + h_score + new_move_count * 0.1
                        heapq.heappush(open_set, (f_score, new_push_count, new_move_count, new_state, path + [current_state]))

        if best_solution:
            print(f"找到最优解决方案！推动次数: {best_push_count}, 总步数: {len(best_solution)}")
            return best_solution

        print("未找到解决方案")
        return None

    def _is_state_solved(self, state):
        player_pos, boxes = state
        box_set = set(boxes)
        for target in self.targets:
            if target not in box_set:
                return False
        return True

    def _apply_move(self, state, direction):
        player_pos, boxes = state
        dx, dy = direction.value
        new_player_pos = (player_pos[0] + dx, player_pos[1] + dy)

        if not self._is_valid_position(new_player_pos):
            return None, False

        if new_player_pos in boxes:
            new_box_pos = (new_player_pos[0] + dx, new_player_pos[1] + dy)

            if not self._is_valid_position(new_box_pos) or new_box_pos in boxes:
                return None, False

            new_boxes = list(boxes)
            new_boxes.remove(new_player_pos)
            new_boxes.append(new_box_pos)
            new_boxes = tuple(sorted(new_boxes))

            return (new_player_pos, new_boxes), True
        else:
            return (new_player_pos, boxes), False

    def _is_valid_position(self, pos):
        x, y = pos
        if x < 0 or x >= len(self.game.map_data[0]) or y < 0 or y >= len(self.game.map_data):
            return False
        return self.game.map_data[y][x] != TileType.WALL

    def _get_state_hash(self, state):
        player_pos, boxes = state
        return (player_pos[0], player_pos[1], boxes)

    def _heuristic(self, state):
        """优化的启发式函数"""
        player_pos, boxes = state

        # 1. 检查死锁
        for box in boxes:
            if self._is_box_deadlocked(box, boxes):
                return float('inf')

        # 2. 计算箱子到目标的曼哈顿距离和
        total_distance = 0
        unmatched_targets = set(self.targets)

        for box in boxes:
            if box in unmatched_targets:
                unmatched_targets.remove(box)
                continue

            min_dist = float('inf')
            for target in unmatched_targets:
                dist = abs(box[0] - target[0]) + abs(box[1] - target[1])
                if dist < min_dist:
                    min_dist = dist

            if min_dist != float('inf'):
                unmatched_targets.remove(target)
                total_distance += min_dist
            else:
                total_distance += 100

        # 3. 计算玩家到最近未匹配箱子的距离
        player_dist = 0
        if unmatched_targets:
            min_player_dist = float('inf')
            for box in boxes:
                if box not in self.targets:
                    dist = abs(player_pos[0] - box[0]) + abs(player_pos[1] - box[1])
                    min_player_dist = min(min_player_dist, dist)
            if min_player_dist != float('inf'):
                player_dist = min_player_dist * 0.5

        return total_distance + player_dist

    def _is_box_deadlocked(self, box, boxes):
        """检查箱子是否死锁"""
        x, y = box

        if box in self.targets:
            return False

        # 检查是否在角落
        up_blocked = not self._is_valid_position((x, y-1)) or (x, y-1) in boxes
        down_blocked = not self._is_valid_position((x, y+1)) or (x, y+1) in boxes
        left_blocked = not self._is_valid_position((x-1, y)) or (x-1, y) in boxes
        right_blocked = not self._is_valid_position((x+1, y)) or (x+1, y) in boxes

        if (up_blocked or down_blocked) and (left_blocked or right_blocked):
            return True

        return False

class MapRenderer:
    def __init__(self, game):
        self.game = game
        self.colors = {
            'wall': (150, 150, 150),
            'wall_dark': (100, 100, 100),
            'floor': (30, 100, 200),
            'box': (255, 220, 50),
            'box_dark': (200, 180, 30),
            'target': (255, 100, 150),
            'player': (50, 255, 100),
            'background': (40, 40, 40),
        }

    def render(self, screen, offset_x=0, offset_y=0):
        tile_size = self.game.tile_size

        for y, row in enumerate(self.game.map_data):
            for x, tile in enumerate(row):
                rect = (offset_x + x * tile_size, offset_y + y * tile_size, tile_size, tile_size)

                if tile == TileType.WALL:
                    self._draw_wall(screen, rect)
                elif tile == TileType.EMPTY:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                elif tile == TileType.TARGET:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)
                elif tile == TileType.BOX:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_box(screen, rect)
                elif tile == TileType.BOX_ON_TARGET:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)
                    self._draw_box(screen, rect, on_target=True)
                elif tile == TileType.PLAYER:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_player(screen, rect)
                elif tile == TileType.PLAYER_ON_TARGET:
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)
                    self._draw_player(screen, rect)

    def _draw_wall(self, screen, rect):
        pygame.draw.rect(screen, self.colors['wall'], rect)
        tile_size = rect[2]
        for i in range(0, tile_size, 8):
            pygame.draw.line(screen, self.colors['wall_dark'], (rect[0], rect[1] + i), (rect[0] + tile_size, rect[1] + i), 1)
            pygame.draw.line(screen, self.colors['wall_dark'], (rect[0] + i, rect[1]), (rect[0] + i, rect[1] + tile_size), 1)
        pygame.draw.rect(screen, self.colors['wall_dark'], rect, 2)

    def _draw_box(self, screen, rect, on_target=False):
        margin = 4
        box_rect = (rect[0] + margin, rect[1] + margin, rect[2] - 2*margin, rect[3] - 2*margin)
        color = self.colors['box'] if not on_target else (255, 200, 50)
        pygame.draw.rect(screen, color, box_rect)
        pygame.draw.rect(screen, (255, 240, 100), (box_rect[0], box_rect[1], box_rect[2], 4))
        pygame.draw.rect(screen, (255, 240, 100), (box_rect[0], box_rect[1], 4, box_rect[3]))
        pygame.draw.rect(screen, self.colors['box_dark'], (box_rect[0], box_rect[1] + box_rect[3] - 4, box_rect[2], 4))
        pygame.draw.rect(screen, self.colors['box_dark'], (box_rect[0] + box_rect[2] - 4, box_rect[1], 4, box_rect[3]))

    def _draw_target(self, screen, rect):
        center_x = rect[0] + rect[2] // 2
        center_y = rect[1] + rect[3] // 2
        radius = rect[2] // 3
        pygame.draw.circle(screen, self.colors['target'], (center_x, center_y), radius)
        pygame.draw.circle(screen, (255, 150, 180), (center_x, center_y), radius - 3)

    def _draw_player(self, screen, rect):
        margin = 6
        player_rect = (rect[0] + margin, rect[1] + margin, rect[2] - 2*margin, rect[3] - 2*margin)
        pygame.draw.rect(screen, self.colors['player'], player_rect, border_radius=3)
        pygame.draw.rect(screen, (100, 255, 150), (player_rect[0], player_rect[1], player_rect[2], 3), border_radius=3)
        center_x = player_rect[0] + player_rect[2] // 2
        center_y = player_rect[1] + player_rect[3] // 2
        dx, dy = self.game.player_direction.value
        arrow_length = player_rect[2] // 3
        end_x = center_x + dx * arrow_length
        end_y = center_y + dy * arrow_length
        pygame.draw.line(screen, (255, 255, 255), (center_x, center_y), (end_x, end_y), 3)

def main():
    pygame.init()

    map_dir = r"C:\Users\123\Desktop\智能车\第二十一届全国大学生智能汽车竞赛智能视觉组调试环境搭建软件\上位机\SmartCar_VR_V1.3\map_file"
    map_files = [os.path.join(map_dir, f"map{i}.txt") for i in range(1, 4)]
    existing_maps = [f for f in map_files if os.path.exists(f)]

    if not existing_maps:
        print("未找到地图文件！")
        return

    current_map_index = 0
    map_data = MapParser.parse_map_file(existing_maps[current_map_index])
    print(f"成功加载地图: {existing_maps[current_map_index]}")

    TILE_SIZE = 40
    game = SokobanGame(map_data, TILE_SIZE)
    solver = FastAStarSolver(game)

    map_width = len(game.map_data[0]) * TILE_SIZE
    map_height = len(game.map_data) * TILE_SIZE
    info_height = 120

    screen = pygame.display.set_mode((map_width + 40, map_height + info_height + 40))
    pygame.display.set_caption("智能车竞赛 - 自动推箱子快速版")
    clock = pygame.time.Clock()

    # 加载字体
    font = None
    small_font = None
    for font_path in ["C:/Windows/Fonts/simhei.ttf", "C:/Windows/Fonts/simsun.ttc", "C:/Windows/Fonts/msyh.ttc"]:
        if os.path.exists(font_path):
            try:
                font = pygame.font.Font(font_path, 24)
                small_font = pygame.font.Font(font_path, 18)
                break
            except:
                continue
    if font is None:
        font = pygame.font.Font(None, 32)
        small_font = pygame.font.Font(None, 24)

    renderer = MapRenderer(game)

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    if not game.auto_solving and not game.solved:
                        print("开始自动求解...")
                        solution_path = solver.solve()
                        if solution_path:
                            print(f"找到解决方案，共{len(solution_path)}步")
                            game.reset_game()
                            game.auto_solving = True
                            game.solution_path = solution_path
                            game.current_step = 0
                            game.start_time = time.time()
                        else:
                            print("未找到解决方案")
                elif event.key == pygame.K_r:
                    game.reset_game()
                elif event.key == pygame.K_n:
                    current_map_index = (current_map_index + 1) % len(existing_maps)
                    map_data = MapParser.parse_map_file(existing_maps[current_map_index])
                    game = SokobanGame(map_data, TILE_SIZE)
                    solver = FastAStarSolver(game)
                    renderer = MapRenderer(game)
                    print(f"切换到地图: {existing_maps[current_map_index]}")
                elif event.key == pygame.K_p:
                    current_map_index = (current_map_index - 1) % len(existing_maps)
                    map_data = MapParser.parse_map_file(existing_maps[current_map_index])
                    game = SokobanGame(map_data, TILE_SIZE)
                    solver = FastAStarSolver(game)
                    renderer = MapRenderer(game)
                    print(f"切换到地图: {existing_maps[current_map_index]}")
                elif not game.auto_solving and not game.solved:
                    if event.key == pygame.K_UP:
                        game.move_player(Direction.UP)
                    elif event.key == pygame.K_DOWN:
                        game.move_player(Direction.DOWN)
                    elif event.key == pygame.K_LEFT:
                        game.move_player(Direction.LEFT)
                    elif event.key == pygame.K_RIGHT:
                        game.move_player(Direction.RIGHT)

        # 自动求解
        if game.auto_solving and not game.solved and game.current_step < len(game.solution_path):
            current_time = time.time()
            if current_time - game.start_time >= 0.3:
                target_state = game.solution_path[game.current_step]
                current_state = game.get_state()
                current_player = current_state[0]
                target_player = target_state[0]
                dx = target_player[0] - current_player[0]
                dy = target_player[1] - current_player[1]

                if dx == 1:
                    game.move_player(Direction.RIGHT)
                elif dx == -1:
                    game.move_player(Direction.LEFT)
                elif dy == 1:
                    game.move_player(Direction.DOWN)
                elif dy == -1:
                    game.move_player(Direction.UP)

                game.current_step += 1
                game.start_time = current_time

        if game.start_time and not game.solved:
            game.time_elapsed = time.time() - game.start_time

        # 绘制
        screen.fill((40, 40, 40))
        renderer.render(screen, 20, 20)

        info_y = 20 + map_height + 20
        try:
            title = font.render("智能车自动推箱子 - 快速A*算法", True, (100, 200, 255))
            screen.blit(title, (20, info_y))
            info_y += 30

            stats_text = f"移动: {game.moves}  推动: {game.pushes}  用时: {game.time_elapsed:.2f}秒"
            stats = small_font.render(stats_text, True, (255, 255, 255))
            screen.blit(stats, (20, info_y))
            info_y += 25

            if game.solved:
                status_text = "状态: 已完成"
                status_color = (100, 255, 100)
            elif game.auto_solving:
                status_text = f"状态: 自动求解中... ({game.current_step}/{len(game.solution_path)})"
                status_color = (255, 200, 100)
            else:
                status_text = "状态: 等待开始 (按空格键自动求解)"
                status_color = (200, 200, 200)

            status = small_font.render(status_text, True, status_color)
            screen.blit(status, (20, info_y))
            info_y += 25

            instructions = "操作: 空格-自动求解  N-下一张  P-上一张  R-重置  方向键-手动控制"
            inst = small_font.render(instructions, True, (150, 150, 150))
            screen.blit(inst, (20, info_y))
        except:
            pass

        pygame.display.flip()
        clock.tick(30)

    pygame.quit()

if __name__ == "__main__":
    main()
