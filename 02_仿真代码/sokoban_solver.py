import pygame
import heapq
import time
from enum import Enum
import copy

class TileType(Enum):
    EMPTY = 0
    WALL = 1
    BOX = 2
    TARGET = 3
    BOX_ON_TARGET = 4
    PLAYER = 5
    PLAYER_ON_TARGET = 6

class Direction(Enum):
    UP = (0, -1)
    DOWN = (0, 1)
    LEFT = (-1, 0)
    RIGHT = (1, 0)

class SokobanGame:
    def __init__(self, map_data, tile_size=60):
        self.tile_size = tile_size
        self.original_map_data = [row[:] for row in map_data]
        self.reset_game()

        # 颜色定义
        self.colors = {
            'background': (240, 240, 240),
            'wall': (100, 100, 100),
            'empty': (255, 255, 255),
            'target': (255, 200, 200),
            'box': (139, 69, 19),
            'box_on_target': (255, 215, 0),
            'player': (70, 130, 180),
            'player_on_target': (255, 140, 0)
        }

        # 游戏统计
        self.moves = 0
        self.pushes = 0
        self.time_elapsed = 0
        self.start_time = None
        self.solved = False

    def reset_game(self):
        """重置游戏到初始状态"""
        self.map_data = [row[:] for row in self.original_map_data]
        self.player_pos = self.find_player()
        self.moves = 0
        self.pushes = 0
        self.time_elapsed = 0
        self.start_time = None
        self.solved = False
        self.solution_path = []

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

        dx, dy = direction.value
        new_x = self.player_pos[0] + dx
        new_y = self.player_pos[1] + dy
        new_pos = (new_x, new_y)

        if not self.is_valid_move(new_pos):
            return False

        current_tile = self.map_data[self.player_pos[1]][self.player_pos[0]]
        target_tile = self.map_data[new_y][new_x]

        # 如果目标是箱子，尝试推动
        if target_tile in [TileType.BOX, TileType.BOX_ON_TARGET]:
            return self.push_box(new_pos, direction)

        # 移动玩家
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

        # 检查新位置是否有箱子
        if self.map_data[box_new_y][box_new_x] in [TileType.BOX, TileType.BOX_ON_TARGET]:
            return False

        # 移动箱子
        self.update_map_for_box_move(box_pos, box_new_pos)
        # 移动玩家到箱子原位置
        self.update_map_for_move(self.player_pos, box_pos)
        self.player_pos = box_pos
        self.moves += 1
        self.pushes += 1

        # 检查是否完成
        self.check_solved()
        return True

    def update_map_for_move(self, from_pos, to_pos):
        """更新地图用于玩家移动"""
        from_tile = self.map_data[from_pos[1]][from_pos[0]]
        to_tile = self.map_data[to_pos[1]][to_pos[0]]

        # 清除原位置
        if from_tile == TileType.PLAYER_ON_TARGET:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.TARGET
        else:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.EMPTY

        # 设置新位置
        if to_tile == TileType.TARGET:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.PLAYER_ON_TARGET
        else:
            self.map_data[to_pos[1]][to_pos[0]] = TileType.PLAYER

    def update_map_for_box_move(self, from_pos, to_pos):
        """更新地图用于箱子移动"""
        from_tile = self.map_data[from_pos[1]][from_pos[0]]
        to_tile = self.map_data[to_pos[1]][to_pos[0]]

        # 清除原位置
        if from_tile == TileType.BOX_ON_TARGET:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.TARGET
        else:
            self.map_data[from_pos[1]][from_pos[0]] = TileType.EMPTY

        # 设置新位置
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
        """获取当前游戏状态（用于A*算法）"""
        boxes = tuple(sorted(self.find_boxes()))
        return (self.player_pos, boxes)

    def get_hashable_state(self):
        """获取可哈希的游戏状态"""
        player_x, player_y = self.player_pos
        boxes = tuple(sorted(self.find_boxes()))
        return (player_x, player_y, boxes)

class AStarSolver:
    def __init__(self, game):
        self.game = game

    def solve(self):
        """使用A*算法求解推箱子"""
        start_state = self.game.get_state()
        start_hash = self.game.get_hashable_state()

        # 初始化优先队列
        open_set = []
        heapq.heappush(open_set, (0, start_state, []))

        # 记录已访问状态
        closed_set = {start_hash: 0}

        max_iterations = 50000  # 防止无限循环
        iterations = 0

        while open_set and iterations < max_iterations:
            iterations += 1
            f_score, current_state, path = heapq.heappop(open_set)

            # 检查是否解决
            if self._is_state_solved(current_state):
                return path + [current_state]

            # 扩展所有可能的移动
            for direction in Direction:
                new_state = self._apply_move(current_state, direction)
                if new_state:
                    new_hash = self._get_state_hash(new_state)

                    # 计算新的g_score
                    g_score = closed_set.get(current_state, 0) + 1

                    # 如果新状态未被访问或找到更短路径
                    if new_hash not in closed_set or g_score < closed_set[new_hash]:
                        closed_set[new_hash] = g_score
                        h_score = self._heuristic(new_state)
                        f_score = g_score + h_score
                        heapq.heappush(open_set, (f_score, new_state, path + [current_state]))

        return None  # 未找到解决方案

    def _is_state_solved(self, state):
        """检查状态是否已解决"""
        player_pos, boxes = state
        targets = self.game.find_targets()

        # 检查所有箱子是否在目标位置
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

        # 检查玩家移动是否有效
        if not self._is_valid_position(new_player_pos):
            return None

        # 检查是否推动箱子
        if new_player_pos in boxes:
            new_box_pos = (new_player_pos[0] + dx, new_player_pos[1] + dy)

            # 检查箱子移动是否有效
            if not self._is_valid_position(new_box_pos) or new_box_pos in boxes:
                return None

            # 移动箱子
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
        """启发式函数：曼哈顿距离"""
        player_pos, boxes = state
        targets = self.game.find_targets()

        if len(boxes) != len(targets):
            return float('inf')

        # 为每个箱子分配最近的目标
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

def create_simple_level():
    """创建简单的测试关卡"""
    level = [
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL],
        [TileType.WALL, TileType.PLAYER, TileType.EMPTY, TileType.BOX, TileType.TARGET, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.WALL, TileType.WALL, TileType.WALL, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.TARGET, TileType.EMPTY, TileType.BOX, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL]
    ]
    return level

def create_medium_level():
    """创建中等难度关卡"""
    level = [
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL],
        [TileType.WALL, TileType.PLAYER, TileType.EMPTY, TileType.BOX, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.WALL, TileType.EMPTY, TileType.BOX, TileType.EMPTY, TileType.TARGET, TileType.WALL],
        [TileType.WALL, TileType.TARGET, TileType.EMPTY, TileType.BOX, TileType.EMPTY, TileType.WALL, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.TARGET, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL, TileType.BOX, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.TARGET, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL]
    ]
    return level

def create_difficult_level():
    """创建困难关卡"""
    level = [
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL],
        [TileType.WALL, TileType.TARGET, TileType.TARGET, TileType.TARGET, TileType.WALL, TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.BOX, TileType.BOX, TileType.BOX, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.EMPTY, TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.PLAYER, TileType.EMPTY, TileType.BOX, TileType.WALL, TileType.BOX, TileType.TARGET, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.BOX, TileType.TARGET, TileType.EMPTY, TileType.WALL],
        [TileType.WALL, TileType.EMPTY, TileType.EMPTY, TileType.EMPTY, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL],
        [TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL, TileType.WALL]
    ]
    return level

def main():
    """主函数"""
    pygame.init()

    # 游戏设置
    TILE_SIZE = 60
    FPS = 30

    # 创建游戏实例
    current_level = 0
    levels = [create_simple_level(), create_medium_level(), create_difficult_level()]

    game = SokobanGame(levels[current_level], TILE_SIZE)

    # 计算窗口大小
    map_width = len(game.map_data[0]) * TILE_SIZE
    map_height = len(game.map_data) * TILE_SIZE
    info_panel_width = 250
    screen_width = map_width + info_panel_width
    screen_height = map_height

    screen = pygame.display.set_mode((screen_width, screen_height))
    pygame.display.set_caption("智能车竞赛 - 人工智能视觉组 推箱子")
    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 36)
    small_font = pygame.font.Font(None, 24)

    # A*求解器
    solver = AStarSolver(game)
    auto_solving = False
    solution_step = 0
    solution_path = []
    solve_start_time = None

    running = True
    while running:
        # 处理事件
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if not auto_solving and not game.solved:
                    if event.key == pygame.K_UP:
                        game.move_player(Direction.UP)
                    elif event.key == pygame.K_DOWN:
                        game.move_player(Direction.DOWN)
                    elif event.key == pygame.K_LEFT:
                        game.move_player(Direction.LEFT)
                    elif event.key == pygame.K_RIGHT:
                        game.move_player(Direction.RIGHT)

                elif event.key == pygame.K_r:
                    # 重置当前关卡
                    game.reset_game()
                    auto_solving = False
                    solution_step = 0
                    solution_path = []
                    solver = AStarSolver(game)

                elif event.key == pygame.K_n:
                    # 下一关
                    current_level = (current_level + 1) % len(levels)
                    game = SokobanGame(levels[current_level], TILE_SIZE)
                    solver = AStarSolver(game)
                    auto_solving = False
                    solution_step = 0
                    solution_path = []

                elif event.key == pygame.K_p:
                    # 上一关
                    current_level = (current_level - 1) % len(levels)
                    game = SokobanGame(levels[current_level], TILE_SIZE)
                    solver = AStarSolver(game)
                    auto_solving = False
                    solution_step = 0
                    solution_path = []

                elif event.key == pygame.K_SPACE:
                    # 开始自动求解
                    if not auto_solving and not game.solved:
                        print("开始使用A*算法求解...")
                        solution_path = solver.solve()

                        if solution_path:
                            print(f"找到解决方案，共{len(solution_path)}步")
                            auto_solving = True
                            solution_step = 0
                            game.reset_game()
                            solve_start_time = time.time()
                        else:
                            print("未找到解决方案")

        # 自动求解模式
        if auto_solving and not game.solved and solution_step < len(solution_path):
            # 每隔一定时间执行一步
            current_time = time.time()
            if current_time - solve_start_time >= 0.5:  # 每0.5秒一步
                target_state = solution_path[solution_step]
                current_state = game.get_state()

                # 计算移动方向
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

                solution_step += 1
                solve_start_time = current_time

        # 更新计时
        if game.start_time and not game.solved:
            game.time_elapsed = time.time() - game.start_time

        # 绘制游戏
        screen.fill(game.colors['background'])

        # 绘制地图
        for y, row in enumerate(game.map_data):
            for x, tile in enumerate(row):
                rect = (x * TILE_SIZE, y * TILE_SIZE, TILE_SIZE, TILE_SIZE)

                if tile == TileType.WALL:
                    pygame.draw.rect(screen, game.colors['wall'], rect)
                    pygame.draw.rect(screen, (80, 80, 80), rect, 2)

                elif tile == TileType.TARGET:
                    pygame.draw.rect(screen, game.colors['empty'], rect)
                    # 绘制目标点
                    center_x = x * TILE_SIZE + TILE_SIZE // 2
                    center_y = y * TILE_SIZE + TILE_SIZE // 2
                    pygame.draw.circle(screen, game.colors['target'], (center_x, center_y), TILE_SIZE // 4)

                elif tile == TileType.BOX:
                    pygame.draw.rect(screen, game.colors['empty'], rect)
                    pygame.draw.rect(screen, game.colors['box'], (rect[0] + 5, rect[1] + 5, TILE_SIZE - 10, TILE_SIZE - 10))
                    pygame.draw.rect(screen, (100, 50, 15), (rect[0] + 5, rect[1] + 5, TILE_SIZE - 10, TILE_SIZE - 10), 2)

                elif tile == TileType.BOX_ON_TARGET:
                    pygame.draw.rect(screen, game.colors['empty'], rect)
                    pygame.draw.rect(screen, game.colors['box_on_target'], (rect[0] + 5, rect[1] + 5, TILE_SIZE - 10, TILE_SIZE - 10))
                    pygame.draw.rect(screen, (200, 150, 0), (rect[0] + 5, rect[1] + 5, TILE_SIZE - 10, TILE_SIZE - 10), 2)

                elif tile == TileType.PLAYER:
                    pygame.draw.rect(screen, game.colors['empty'], rect)
                    pygame.draw.circle(screen, game.colors['player'], (x * TILE_SIZE + TILE_SIZE // 2, y * TILE_SIZE + TILE_SIZE // 2), TILE_SIZE // 3)

                elif tile == TileType.PLAYER_ON_TARGET:
                    pygame.draw.rect(screen, game.colors['empty'], rect)
                    # 绘制目标点
                    center_x = x * TILE_SIZE + TILE_SIZE // 2
                    center_y = y * TILE_SIZE + TILE_SIZE // 2
                    pygame.draw.circle(screen, game.colors['target'], (center_x, center_y), TILE_SIZE // 4)
                    pygame.draw.circle(screen, game.colors['player'], (center_x, center_y), TILE_SIZE // 3)

        # 绘制信息面板
        info_x = map_width
        y_offset = 20

        # 标题
        title_text = font.render("推箱子", True, (0, 0, 0))
        screen.blit(title_text, (info_x + 20, y_offset))
        y_offset += 50

        # 当前关卡
        level_text = small_font.render(f"当前关卡: {current_level + 1}/{len(levels)}", True, (0, 0, 0))
        screen.blit(level_text, (info_x + 20, y_offset))
        y_offset += 30

        # 移动次数
        moves_text = small_font.render(f"移动次数: {game.moves}", True, (0, 0, 0))
        screen.blit(moves_text, (info_x + 20, y_offset))
        y_offset += 30

        # 推动次数
        pushes_text = small_font.render(f"推动次数: {game.pushes}", True, (0, 0, 0))
        screen.blit(pushes_text, (info_x + 20, y_offset))
        y_offset += 30

        # 时间
        time_text = small_font.render(f"用时: {game.time_elapsed:.2f}秒", True, (0, 0, 0))
        screen.blit(time_text, (info_x + 20, y_offset))
        y_offset += 40

        # 状态
        if game.solved:
            status_text = font.render("完成!", True, (0, 200, 0))
        elif auto_solving:
            status_text = font.render("自动求解中...", True, (200, 100, 0))
        else:
            status_text = font.render("进行中", True, (0, 0, 200))

        screen.blit(status_text, (info_x + 20, y_offset))
        y_offset += 50

        # 操作说明
        instructions = [
            "操作说明:",
            "方向键: 移动",
            "R: 重置当前关卡",
            "N: 下一关",
            "P: 上一关",
            "空格: A*自动求解"
        ]

        for instruction in instructions:
            inst_text = small_font.render(instruction, True, (50, 50, 50))
            screen.blit(inst_text, (info_x + 20, y_offset))
            y_offset += 25

        # 求解进度
        if auto_solving and solution_path:
            progress_text = small_font.render(f"求解进度: {solution_step}/{len(solution_path)}", True, (0, 100, 150))
            screen.blit(progress_text, (info_x + 20, y_offset))
            y_offset += 25

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()

if __name__ == "__main__":
    main()
