# -*- coding: utf-8 -*-
"""
算法对比测试 - 比较原始A*和优化A*的性能
"""
import os
import time
from sokoban_map_only import SokobanGame as OriginalGame, AStarSolver as OriginalSolver, MapParser
from sokoban_optimized import SokobanGame as OptimizedGame, OptimizedAStarSolver as OptimizedSolver

def test_algorithm(map_path, algorithm_name, solver_class, game_class):
    """测试单个算法"""
    print(f"\n{'='*60}")
    print(f"测试: {algorithm_name}")
    print(f"地图: {os.path.basename(map_path)}")
    print(f"{'='*60}")

    try:
        # 解析地图
        map_data = MapParser.parse_map_file(map_path)

        # 创建游戏和求解器
        game = game_class(map_data)
        solver = solver_class(game)

        # 统计信息
        boxes = game.find_boxes()
        targets = game.find_targets()
        print(f"箱子数量: {len(boxes)}")
        print(f"目标数量: {len(targets)}")

        # 求解
        start_time = time.time()
        solution = solver.solve()
        solve_time = time.time() - start_time

        if solution:
            print(f"\n[OK] 求解成功!")
            print(f"求解时间: {solve_time:.4f}秒")
            print(f"总步数: {len(solution)}")

            # 验证解决方案
            game.reset_game()
            push_count = 0
            for i in range(len(solution) - 1):
                current_state = solution[i]
                next_state = solution[i + 1]

                current_player = current_state[0]
                next_player = next_state[0]

                dx = next_player[0] - current_player[0]
                dy = next_player[1] - current_player[1]

                from sokoban_map_only import Direction
                if dx == 1:
                    moved = game.move_player(Direction.RIGHT)
                elif dx == -1:
                    moved = game.move_player(Direction.LEFT)
                elif dy == 1:
                    moved = game.move_player(Direction.DOWN)
                elif dy == -1:
                    moved = game.move_player(Direction.UP)
                else:
                    moved = False

                if moved and game.pushes > push_count:
                    push_count = game.pushes

            print(f"推动次数: {push_count}")
            print(f"移动次数: {game.moves}")

            if game.is_solved():
                print("[OK] 验证成功!")
                return {
                    'success': True,
                    'time': solve_time,
                    'steps': len(solution),
                    'pushes': push_count,
                    'moves': game.moves
                }
            else:
                print("[FAIL] 验证失败!")
                return {'success': False}
        else:
            print("[FAIL] 未找到解决方案")
            return {'success': False}

    except Exception as e:
        print(f"[FAIL] 测试失败: {e}")
        import traceback
        traceback.print_exc()
        return {'success': False}

def main():
    """主函数"""
    print("="*60)
    print("算法对比测试")
    print("="*60)

    # 官方地图文件路径
    map_dir = r"C:\Users\123\Desktop\智能车\第二十一届全国大学生智能汽车竞赛智能视觉组调试环境搭建软件\上位机\SmartCar_VR_V1.3\map_file"

    map_files = [
        os.path.join(map_dir, "map1.txt"),
        os.path.join(map_dir, "map2.txt"),
    ]

    # 测试结果
    results = []

    for map_file in map_files:
        if not os.path.exists(map_file):
            print(f"[WARN] 地图文件不存在: {map_file}")
            continue

        map_name = os.path.basename(map_file)
        print(f"\n\n{'#'*60}")
        print(f"# 测试地图: {map_name}")
        print(f"{'#'*60}")

        # 测试原始A*算法
        result_original = test_algorithm(
            map_file,
            "原始A*算法",
            OriginalSolver,
            OriginalGame
        )

        # 测试优化A*算法
        result_optimized = test_algorithm(
            map_file,
            "优化A*算法",
            OptimizedSolver,
            OptimizedGame
        )

        results.append({
            'map': map_name,
            'original': result_original,
            'optimized': result_optimized
        })

    # 输出对比总结
    print(f"\n\n{'='*60}")
    print("对比总结")
    print(f"{'='*60}")

    for result in results:
        print(f"\n地图: {result['map']}")
        print("-"*60)

        orig = result['original']
        opt = result['optimized']

        if orig['success'] and opt['success']:
            print(f"{'指标':<20} {'原始A*':<15} {'优化A*':<15} {'改进':<15}")
            print("-"*60)

            # 求解时间
            time_improvement = ((orig['time'] - opt['time']) / orig['time']) * 100
            print(f"{'求解时间':<20} {orig['time']:.4f}s{'':<8} {opt['time']:.4f}s{'':<8} {time_improvement:+.1f}%")

            # 总步数
            steps_improvement = ((orig['steps'] - opt['steps']) / orig['steps']) * 100
            print(f"{'总步数':<20} {orig['steps']:<15} {opt['steps']:<15} {steps_improvement:+.1f}%")

            # 推动次数
            pushes_improvement = ((orig['pushes'] - opt['pushes']) / orig['pushes']) * 100
            print(f"{'推动次数':<20} {orig['pushes']:<15} {opt['pushes']:<15} {pushes_improvement:+.1f}%")

            # 移动次数
            moves_improvement = ((orig['moves'] - opt['moves']) / orig['moves']) * 100
            print(f"{'移动次数':<20} {orig['moves']:<15} {opt['moves']:<15} {moves_improvement:+.1f}%")

        else:
            print(f"原始A*: {'成功' if orig['success'] else '失败'}")
            print(f"优化A*: {'成功' if opt['success'] else '失败'}")

if __name__ == "__main__":
    main()
