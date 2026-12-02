# -*- coding: utf-8 -*-
"""
智能车竞赛 - 自动推箱子VR版
模仿官方软件界面设计，支持双视角显示（俯视+第一视角）
"""
import pygame
import heapq
import time
import math
from enum import Enum
import os

class TileType(Enum):
    """地图元素类型定义"""
    WALL = '#'
    EMPTY = '-'
    BOX = '$'
    TARGET = '.'
    BOX_ON_TARGET = '*'
    PLAYER = '@'
    PLAYER_ON_TARGET = '+'

class Direction(Enum):
    """方向定义"""
    UP = (0, -1)
    DOWN = (0, 1)
    LEFT = (-1, 0)
    RIGHT = (1, 0)

class MapParser:
    """地图解析器"""

    @staticmethod
    def parse_map_file(file_path, auto_place_player=True):
        """解析地图文件"""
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

        # 如果没有玩家标记，自动放置玩家到第一个空地位置
        if auto_place_player and not has_player:
            for y, row in enumerate(map_data):
                for x, tile in enumerate(row):
                    if tile == TileType.EMPTY:
                        if MapParser._is_safe_player_position(map_data, x, y):
                            map_data[y][x] = TileType.PLAYER
                            break
                if has_player:
                    break

        return map_data

    @staticmethod
    def _is_safe_player_position(map_data, x, y):
        """检查是否是安全的玩家放置位置"""
        directions = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if 0 <= ny < len(map_data) and 0 <= nx < len(map_data[0]):
                if map_data[ny][nx] in [TileType.BOX, TileType.BOX_ON_TARGET]:
                    return False
        return True

class SokobanGame:
    """推箱子游戏类"""

    def __init__(self, map_data, tile_size=40):
        self.tile_size = tile_size
        self.map_data = [row[:] for row in map_data]
        self.original_map_data = [row[:] for row in map_data]
        self.player_pos = self.find_player()
        self.player_direction = Direction.DOWN  # 玩家朝向

        # 游戏统计
        self.moves = 0
        self.pushes = 0
        self.time_elapsed = 0
        self.start_time = None
        self.solved = False

        # 自动求解相关
        self.auto_solving = False
        self.solution_path = []
        self.current_step = 0

    def find_player(self):
        """查找玩家位置"""
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.PLAYER, TileType.PLAYER_ON_TARGET]:
                    return (x, y)
        return None

    def find_boxes(self):
        """查找所有箱子位置"""
        boxes = []
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
                    boxes.append((x, y))
        return boxes

    def find_targets(self):
        """查找所有目标位置"""
        targets = []
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile in [TileType.TARGET, TileType.BOX_ON_TARGET, TileType.PLAYER_ON_TARGET]:
                    targets.append((x, y))
        return targets

    def is_valid_move(self, pos):
        """检查位置是否有效"""
        x, y = pos
        if x < 0 or x >= len(self.map_data[0]) or y < 0 or y >= len(self.map_data):
            return False
        return self.map_data[y][x] != TileType.WALL

    def move_player(self, direction):
        """移动玩家"""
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

        current_tile = self.map_data[self.player_pos[1]][self.player_pos[0]]
        target_tile = self.map_data[new_y][new_x]

        if target_tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
            return self.push_box(new_pos, direction)

        self.update_map_for_move(self.player_pos, new_pos)
        self.player_pos = new_pos
        self.moves += 1
        return True

    def push_box(self, box_pos, direction):
        """推动箱子"""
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
        """更新地图用于玩家移动"""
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
        """更新地图用于箱子移动"""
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
        """检查是否完成所有目标"""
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
        """检查游戏是否完成"""
        for y, row in enumerate(self.map_data):
            for x, tile in enumerate(row):
                if tile == TileType.TARGET or tile == TileType.BOX:
                    return False
        return True

    def get_state(self):
        """获取当前游戏状态"""
        boxes = tuple(sorted(self.find_boxes()))
        return (self.player_pos, boxes)

    def get_hashable_state(self):
        """获取可哈希的游戏状态"""
        player_x, player_y = self.player_pos
        boxes = tuple(sorted(self.find_boxes()))
        return (player_x, player_y, boxes)

    def reset_game(self):
        """重置游戏到初始状态"""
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

class AStarSolver:
    """A*算法求解器"""

    def __init__(self, game):
        self.game = game

    def solve(self):
        """使用A*算法求解推箱子"""
        print("开始A*算法求解...")
        start_state = self.game.get_state()
        start_hash = self.game.get_hashable_state()

        open_set = []
        heapq.heappush(open_set, (0, start_state, []))

        closed_set = {start_hash: 0}

        max_iterations = 500000
        iterations = 0

        while open_set and iterations < max_iterations:
            iterations += 1
            f_score, current_state, path = heapq.heappop(open_set)

            if self._is_state_solved(current_state):
                print(f"找到解决方案！搜索状态数: {iterations}, 步数: {len(path)}")
                return path + [current_state]

            for direction in Direction:
                new_state = self._apply_move(current_state, direction)
                if new_state:
                    new_hash = self._get_state_hash(new_state)
                    g_score = closed_set.get(current_state, 0) + 1

                    if new_hash not in closed_set or g_score < closed_set[new_hash]:
                        closed_set[new_hash] = g_score
                        h_score = self._heuristic(new_state)
                        f_score = g_score + h_score
                        heapq.heappush(open_set, (f_score, new_state, path + [current_state]))

        print("未找到解决方案（可能无解或需要更多迭代次数）")
        return None

    def _is_state_solved(self, state):
        """检查状态是否已解决"""
        player_pos, boxes = state
        targets = self.game.find_targets()
        box_set = set(boxes)
        for target in targets:
            if target not in box_set:
                return False
        return True

    def _apply_move(self, state, direction):
        """应用移动到状态"""
        player_pos, boxes = state
        dx, dy = direction.value
        new_player_pos = (player_pos[0] + dx, player_pos[1] + dy)

        if not self._is_valid_position(new_player_pos):
            return None

        if new_player_pos in boxes:
            new_box_pos = (new_player_pos[0] + dx, new_player_pos[1] + dy)

            if not self._is_valid_position(new_box_pos) or new_box_pos in boxes:
                return None

            new_boxes = list(boxes)
            new_boxes.remove(new_player_pos)
            new_boxes.append(new_box_pos)
            new_boxes = tuple(sorted(new_boxes))

            return (new_player_pos, new_boxes)
        else:
            return (new_player_pos, boxes)

    def _is_valid_position(self, pos):
        """检查位置是否有效"""
        x, y = pos
        if x < 0 or x >= len(self.game.map_data[0]) or y < 0 or y >= len(self.game.map_data):
            return False
        return self.game.map_data[y][x] != TileType.WALL

    def _get_state_hash(self, state):
        """获取状态的可哈希表示"""
        player_pos, boxes = state
        return (player_pos[0], player_pos[1], boxes)

    def _heuristic(self, state):
        """启发式函数：曼哈顿距离 + 锁定检测"""
        player_pos, boxes = state
        targets = self.game.find_targets()

        if len(boxes) != len(targets):
            return float('inf')

        for box in boxes:
            if self._is_box_locked(box, boxes, targets):
                return float('inf')

        total_distance = 0
        used_targets = set()

        for box in boxes:
            min_dist = float('inf')
            closest_target = None

            for target in targets:
                if target not in used_targets:
                    dist = abs(box[0] - target[0]) + abs(box[1] - target[1])
                    if dist < min_dist:
                        min_dist = dist
                        closest_target = target

            if closest_target:
                used_targets.add(closest_target)
                total_distance += min_dist

        return total_distance

    def _is_box_locked(self, box, boxes, targets):
        """检查箱子是否被锁定在死角"""
        x, y = box

        if (x, y) in targets:
            return False

        horizontal_wall = (self.game.map_data[y][x-1] == TileType.WALL or
                          self.game.map_data[y][x+1] == TileType.WALL)
        vertical_wall = (self.game.map_data[y-1][x] == TileType.WALL or
                        self.game.map_data[y+1][x] == TileType.WALL)

        return horizontal_wall and vertical_wall

class VRGameRenderer:
    """VR风格游戏渲染器 - 模仿官方软件界面"""

    def __init__(self, game, screen_width=1200, screen_height=600):
        self.game = game
        self.screen_width = screen_width
        self.screen_height = screen_height

        # 颜色定义 - 模仿官方软件风格
        self.colors = {
            'wall': (150, 150, 150),          # 灰色墙
            'wall_dark': (100, 100, 100),     # 深色墙边
            'floor': (30, 100, 200),          # 蓝色地面
            'floor_light': (50, 120, 220),    # 亮蓝色
            'box': (255, 220, 50),            # 黄色箱子
            'box_dark': (200, 180, 30),       # 深色箱子
            'target': (255, 100, 150),        # 粉色目标
            'player': (50, 255, 100),         # 绿色玩家
            'player_dark': (30, 200, 80),     # 深色玩家
            'background': (40, 40, 40),       # 深色背景
            'panel': (60, 60, 60),            # 面板背景
            'text': (255, 255, 255),          # 白色文字
            'highlight': (100, 200, 255),     # 高亮颜色
        }

        # 计算地图显示区域
        self.map_width = len(game.map_data[0]) * game.tile_size
        self.map_height = len(game.map_data) * game.tile_size

        # 俯视图区域（左侧）
        self.top_view_rect = pygame.Rect(10, 10, self.map_width + 20, self.map_height + 20)

        # 第一视角区域（右侧）
        self.first_view_rect = pygame.Rect(self.top_view_rect.right + 10, 10,
                                          screen_width - self.top_view_rect.right - 20,
                                          self.map_height + 20)

        # 信息面板区域
        self.info_rect = pygame.Rect(10, self.top_view_rect.bottom + 10,
                                     screen_width - 20, screen_height - self.top_view_rect.bottom - 20)

    def render(self, screen, font, small_font):
        """渲染游戏界面"""
        # 清空背景
        screen.fill(self.colors['background'])

        # 绘制俯视图
        self._render_top_view(screen)

        # 绘制第一视角
        self._render_first_person_view(screen)

        # 绘制信息面板
        self._render_info_panel(screen, font, small_font)

    def _render_top_view(self, screen):
        """渲染俯视图"""
        # 绘制边框
        pygame.draw.rect(screen, self.colors['panel'], self.top_view_rect)
        pygame.draw.rect(screen, self.colors['highlight'], self.top_view_rect, 3)

        # 绘制地图
        map_start_x = self.top_view_rect.x + 10
        map_start_y = self.top_view_rect.y + 10

        for y, row in enumerate(self.game.map_data):
            for x, tile in enumerate(row):
                rect = (map_start_x + x * self.game.tile_size,
                       map_start_y + y * self.game.tile_size,
                       self.game.tile_size, self.game.tile_size)

                if tile == TileType.WALL:
                    # 绘制灰色格子墙
                    self._draw_wall(screen, rect)

                elif tile == TileType.EMPTY:
                    # 绘制蓝色地面
                    pygame.draw.rect(screen, self.colors['floor'], rect)

                elif tile == TileType.TARGET:
                    # 绘制蓝色地面 + 粉色目标点
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)

                elif tile == TileType.BOX:
                    # 绘制蓝色地面 + 黄色箱子
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_box(screen, rect)

                elif tile == TileType.BOX_ON_TARGET:
                    # 绘制蓝色地面 + 粉色目标 + 黄色箱子
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)
                    self._draw_box(screen, rect, on_target=True)

                elif tile == TileType.PLAYER:
                    # 绘制蓝色地面 + 绿色玩家
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_player(screen, rect)

                elif tile == TileType.PLAYER_ON_TARGET:
                    # 绘制蓝色地面 + 粉色目标 + 绿色玩家
                    pygame.draw.rect(screen, self.colors['floor'], rect)
                    self._draw_target(screen, rect)
                    self._draw_player(screen, rect)

    def _draw_wall(self, screen, rect):
        """绘制灰色格子墙"""
        # 绘制灰色方块
        pygame.draw.rect(screen, self.colors['wall'], rect)
        # 绘制格子纹理
        tile_size = rect[2]
        for i in range(0, tile_size, 8):
            pygame.draw.line(screen, self.colors['wall_dark'],
                           (rect[0], rect[1] + i), (rect[0] + tile_size, rect[1] + i), 1)
            pygame.draw.line(screen, self.colors['wall_dark'],
                           (rect[0] + i, rect[1]), (rect[0] + i, rect[1] + tile_size), 1)
        # 绘制边框
        pygame.draw.rect(screen, self.colors['wall_dark'], rect, 2)

    def _draw_box(self, screen, rect, on_target=False):
        """绘制黄色箱子"""
        margin = 4
        box_rect = (rect[0] + margin, rect[1] + margin,
                   rect[2] - 2*margin, rect[3] - 2*margin)

        # 绘制黄色方块
        color = self.colors['box'] if not on_target else (255, 200, 50)
        pygame.draw.rect(screen, color, box_rect)

        # 绘制高光效果
        pygame.draw.rect(screen, (255, 240, 100), (box_rect[0], box_rect[1], box_rect[2], 4))
        pygame.draw.rect(screen, (255, 240, 100), (box_rect[0], box_rect[1], 4, box_rect[3]))

        # 绘制阴影
        pygame.draw.rect(screen, self.colors['box_dark'],
                        (box_rect[0], box_rect[1] + box_rect[3] - 4, box_rect[2], 4))
        pygame.draw.rect(screen, self.colors['box_dark'],
                        (box_rect[0] + box_rect[2] - 4, box_rect[1], 4, box_rect[3]))

    def _draw_target(self, screen, rect):
        """绘制粉色目标点"""
        center_x = rect[0] + rect[2] // 2
        center_y = rect[1] + rect[3] // 2
        radius = rect[2] // 3

        # 绘制粉色圆点
        pygame.draw.circle(screen, self.colors['target'], (center_x, center_y), radius)
        pygame.draw.circle(screen, (255, 150, 180), (center_x, center_y), radius - 3)

    def _draw_player(self, screen, rect):
        """绘制绿色玩家"""
        margin = 6
        player_rect = (rect[0] + margin, rect[1] + margin,
                      rect[2] - 2*margin, rect[3] - 2*margin)

        # 绘制绿色方块
        pygame.draw.rect(screen, self.colors['player'], player_rect, border_radius=3)

        # 绘制高光
        pygame.draw.rect(screen, (100, 255, 150),
                        (player_rect[0], player_rect[1], player_rect[2], 3), border_radius=3)

        # 绘制方向指示器
        center_x = player_rect[0] + player_rect[2] // 2
        center_y = player_rect[1] + player_rect[3] // 2

        # 根据朝向绘制箭头
        dx, dy = self.game.player_direction.value
        arrow_length = player_rect[2] // 3
        end_x = center_x + dx * arrow_length
        end_y = center_y + dy * arrow_length

        pygame.draw.line(screen, (255, 255, 255), (center_x, center_y), (end_x, end_y), 3)

    def _render_first_person_view(self, screen):
        """渲染第一视角"""
        # 绘制边框
        pygame.draw.rect(screen, self.colors['panel'], self.first_view_rect)
        pygame.draw.rect(screen, self.colors['highlight'], self.first_view_rect, 3)

        # 第一视角渲染逻辑（简化版）
        view_center_x = self.first_view_rect.centerx
        view_center_y = self.first_view_rect.centery
        view_width = self.first_view_rect.width - 40
        view_height = self.first_view_rect.height - 40

        # 绘制透视背景
        for i in range(10):
            alpha = 255 - i * 20
            color = (40 + i * 5, 60 + i * 5, 80 + i * 5)
            rect_height = view_height // 10
            pygame.draw.rect(screen, color,
                           (view_center_x - view_width//2,
                            view_center_y - view_height//2 + i * rect_height,
                            view_width, rect_height))

        # 绘制第一视角文字
        font = pygame.font.Font(None, 36)
        text = font.render("第一视角 (First Person View)", True, self.colors['text'])
        text_rect = text.get_rect(center=(view_center_x, self.first_view_rect.top + 30))
        screen.blit(text, text_rect)

        # 绘制简化场景
        # 地面
        ground_points = [
            (view_center_x - view_width//3, view_center_y + view_height//4),
            (view_center_x + view_width//3, view_center_y + view_height//4),
            (view_center_x + view_width//2, view_center_y + view_height//2),
            (view_center_x - view_width//2, view_center_y + view_height//2)
        ]
        pygame.draw.polygon(screen, self.colors['floor'], ground_points)

        # 绘制前方元素（简化表示）
        player_x, player_y = self.game.player_pos
        direction = self.game.player_direction

        # 检测前方元素
        front_x = player_x + direction.value[0] * 2
        front_y = player_y + direction.value[1] * 2

        if 0 <= front_y < len(self.game.map_data) and 0 <= front_x < len(self.game.map_data[0]):
            front_tile = self.game.map_data[front_y][front_x]

            if front_tile == TileType.WALL:
                # 绘制前方墙壁
                wall_rect = pygame.Rect(view_center_x - 60, view_center_y - 40, 120, 80)
                pygame.draw.rect(screen, self.colors['wall'], wall_rect)
                self._draw_wall(screen, wall_rect)
            elif front_tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
                # 绘制前方箱子
                box_rect = pygame.Rect(view_center_x - 40, view_center_y - 20, 80, 60)
                self._draw_box(screen, box_rect)

    def _render_info_panel(self, screen, font, small_font):
        """渲染信息面板"""
        # 绘制面板背景
        pygame.draw.rect(screen, self.colors['panel'], self.info_rect)
        pygame.draw.rect(screen, self.colors['highlight'], self.info_rect, 2)

        # 信息文本
        info_x = self.info_rect.x + 20
        info_y = self.info_rect.y + 15
        line_height = 25

        # 标题
        title = font.render("智能车自动推箱子 - A*算法", True, self.colors['highlight'])
        screen.blit(title, (info_x, info_y))
        info_y += line_height + 10

        # 统计信息
        stats = [
            f"移动次数: {self.game.moves}",
            f"推动次数: {self.game.pushes}",
            f"用时: {self.game.time_elapsed:.2f}秒",
            f"状态: {'已完成' if self.game.solved else '自动求解中...' if self.game.auto_solving else '等待开始'}",
        ]

        for stat in stats:
            text = small_font.render(stat, True, self.colors['text'])
            screen.blit(text, (info_x, info_y))
            info_y += line_height

        # 操作说明
        info_y += 10
        instructions = [
            "操作说明:",
            "空格: 启动A*自动求解",
            "N: 下一张地图  P: 上一张地图",
            "R: 重置  方向键: 手动控制"
        ]

        for instruction in instructions:
            text = small_font.render(instruction, True, self.colors['text'])
            screen.blit(text, (info_x, info_y))
            info_y += line_height

        # 求解进度
        if self.game.auto_solving and self.game.solution_path:
            info_y += 10
            progress_text = f"求解进度: {self.game.current_step}/{len(self.game.solution_path)}"
            text = small_font.render(progress_text, True, self.colors['highlight'])
            screen.blit(text, (info_x, info_y))

            # 进度条
            info_y += 20
            progress_width = 300
            progress_height = 15
            progress_x = info_x
            pygame.draw.rect(screen, (100, 100, 100),
                           (progress_x, info_y, progress_width, progress_height))
            if len(self.game.solution_path) > 0:
                progress_fill = (self.game.current_step / len(self.game.solution_path)) * progress_width
                pygame.draw.rect(screen, self.colors['highlight'],
                               (progress_x, info_y, progress_fill, progress_height))
            pygame.draw.rect(screen, self.colors['text'],
                           (progress_x, info_y, progress_width, progress_height), 1)

def main():
    """主函数"""
    pygame.init()

    # 官方地图文件路径
    map_dir = r"C:\Users\123\Desktop\智能车\第二十一届全国大学生智能汽车竞赛智能视觉组调试环境搭建软件\上位机\SmartCar_VR_V1.3\map_file"

    # 地图文件列表
    map_files = [
        os.path.join(map_dir, "map1.txt"),
        os.path.join(map_dir, "map2.txt"),
        os.path.join(map_dir, "map3.txt")
    ]

    # 过滤存在的地图文件
    existing_maps = [f for f in map_files if os.path.exists(f)]

    if not existing_maps:
        print("未找到地图文件！")
        return

    # 解析第一个地图
    current_map_index = 0
    try:
        map_data = MapParser.parse_map_file(existing_maps[current_map_index])
        print(f"成功加载地图: {existing_maps[current_map_index]}")
    except Exception as e:
        print(f"地图解析失败: {e}")
        return

    # 创建游戏实例
    TILE_SIZE = 35
    game = SokobanGame(map_data, TILE_SIZE)
    solver = AStarSolver(game)

    # 计算窗口大小
    map_width = len(game.map_data[0]) * TILE_SIZE
    map_height = len(game.map_data) * TILE_SIZE
    screen_width = map_width + 400 + 40  # 俯视图 + 第一视角 + 边距
    screen_height = map_height + 150 + 20  # 地图 + 信息面板 + 边距

    screen = pygame.display.set_mode((screen_width, screen_height))
    pygame.display.set_caption("智能车竞赛 - 自动推箱子VR版 (模仿官方软件)")
    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 32)
    small_font = pygame.font.Font(None, 24)

    # 创建渲染器
    renderer = VRGameRenderer(game, screen_width, screen_height)

    running = True
    while running:
        # 处理事件
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    # 开始自动求解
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
                    # 重置当前地图
                    game.reset_game()

                elif event.key == pygame.K_n:
                    # 下一张地图
                    current_map_index = (current_map_index + 1) % len(existing_maps)
                    try:
                        map_data = MapParser.parse_map_file(existing_maps[current_map_index])
                        game = SokobanGame(map_data, TILE_SIZE)
                        solver = AStarSolver(game)
                        renderer = VRGameRenderer(game, screen_width, screen_height)
                        print(f"切换到地图: {existing_maps[current_map_index]}")
                    except Exception as e:
                        print(f"地图切换失败: {e}")

                elif event.key == pygame.K_p:
                    # 上一张地图
                    current_map_index = (current_map_index - 1) % len(existing_maps)
                    try:
                        map_data = MapParser.parse_map_file(existing_maps[current_map_index])
                        game = SokobanGame(map_data, TILE_SIZE)
                        solver = AStarSolver(game)
                        renderer = VRGameRenderer(game, screen_width, screen_height)
                        print(f"切换到地图: {existing_maps[current_map_index]}")
                    except Exception as e:
                        print(f"地图切换失败: {e}")

                # 手动控制
                elif not game.auto_solving and not game.solved:
                    if event.key == pygame.K_UP:
                        game.move_player(Direction.UP)
                    elif event.key == pygame.K_DOWN:
                        game.move_player(Direction.DOWN)
                    elif event.key == pygame.K_LEFT:
                        game.move_player(Direction.LEFT)
                    elif event.key == pygame.K_RIGHT:
                        game.move_player(Direction.RIGHT)

        # 自动求解模式
        if game.auto_solving and not game.solved and game.current_step < len(game.solution_path):
            current_time = time.time()
            if current_time - game.start_time >= 0.3:  # 每0.3秒一步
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

        # 更新计时
        if game.start_time and not game.solved:
            game.time_elapsed = time.time() - game.start_time

        # 渲染游戏
        renderer.render(screen, font, small_font)

        pygame.display.flip()
        clock.tick(30)

    pygame.quit()

if __name__ == "__main__":
    main()
