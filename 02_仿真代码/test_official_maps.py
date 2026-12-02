# -*- coding: utf-8 -*-
"""
测试官方地图的脚本
自动加载并测试所有官方地图的A*求解性能
"""
import os
import sys
import time
from auto_sokoban import MapParser, SokobanGame, AStarSolver

def test_map(map_path):
    """测试单个地图"""
    print(f"\n{'='*50}")
    print(f"测试地图: {os.path.basename(map_path)}")
    print(f"{'='*50}")

    try:
        # 解析地图
        start_time = time.time()
        map_data = MapParser.parse_map_file(map_path)
        parse_time = time.time() - start_time
        print(f"地图解析时间: {parse_time:.4f}秒")

        # 创建游戏
        game = SokobanGame(map_data)

        # 显示地图信息
        print(f"地图尺寸: {len(map_data[0])} x {len(map_data)}")
        print(f"玩家位置: {game.player_pos}")
        boxes = game.find_boxes()
        targets = game.find_targets()
        print(f"箱子数量: {len(boxes)}")
        print(f"目标数量: {len(targets)}")
        print(f"箱子位置: {boxes}")
        print(f"目标位置: {targets}")

        # 检查地图有效性
        if len(boxes) != len(targets):
            print("警告: 箱子数量与目标数量不匹配！")
            return False

        # 创建求解器
        solver = AStarSolver(game)

        # 求解
        print("\n开始A*算法求解...")
        solve_start = time.time()

        solution = solver.solve()

        solve_time = time.time() - solve_start

        if solution:
            print(f"[OK] 找到解决方案！")
            print(f"   求解时间: {solve_time:.4f}秒")
            print(f"   最优步数: {len(solution)}")

            # 执行解决方案验证
            game.reset_game()
            print(f"\n执行解决方案验证...")
            for step in solution:
                current_state = game.get_state()
                next_state = solution[solution.index(step) + 1] if solution.index(step) < len(solution) - 1 else step

                current_player = current_state[0]
                next_player = next_state[0]

                # 确定移动方向
                dx = next_player[0] - current_player[0]
                dy = next_player[1] - current_player[1]

                from auto_sokoban import Direction
                if dx == 1:
                    game.move_player(Direction.RIGHT)
                elif dx == -1:
                    game.move_player(Direction.LEFT)
                elif dy == 1:
                    game.move_player(Direction.DOWN)
                elif dy == -1:
                    game.move_player(Direction.UP)

            if game.is_solved():
                print(f"[OK] 验证成功！游戏已解决")
                print(f"   总移动次数: {game.moves}")
                print(f"   总推动次数: {game.pushes}")
            else:
                print(f"[FAIL] 验证失败！游戏未解决")
                return False

        else:
            print(f"[FAIL] 未找到解决方案")
            return False

        return True

    except Exception as e:
        print(f"[FAIL] 测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False

def main():
    """主函数"""
    print("=" * 50)
    print("官方地图A*算法测试")
    print("=" * 50)

    # 官方地图文件路径
    map_dir = r"C:\Users\123\Desktop\智能车\第二十一届全国大学生智能汽车竞赛智能视觉组调试环境搭建软件\上位机\SmartCar_VR_V1.3\map_file"

    # 地图文件列表
    map_files = [
        os.path.join(map_dir, "map1.txt"),
        os.path.join(map_dir, "map2.txt"),
        os.path.join(map_dir, "map3.txt")
    ]

    # 测试结果统计
    test_results = []
    total_solve_time = 0
    total_steps = 0

    # 测试每个地图
    for map_file in map_files:
        if os.path.exists(map_file):
            success = test_map(map_file)

            # 记录结果
            if success:
                # 创建新的游戏实例来获取统计数据
                map_data = MapParser.parse_map_file(map_file)
                game = SokobanGame(map_data)
                solver = AStarSolver(game)

                start_time = time.time()
                solution = solver.solve()
                solve_time = time.time() - start_time

                test_results.append({
                    'name': os.path.basename(map_file),
                    'success': True,
                    'time': solve_time,
                    'steps': len(solution) if solution else 0
                })

                total_solve_time += solve_time
                total_steps += len(solution) if solution else 0
            else:
                test_results.append({
                    'name': os.path.basename(map_file),
                    'success': False,
                    'time': 0,
                    'steps': 0
                })
        else:
            print(f"[WARN] 地图文件不存在: {map_file}")

    # 输出测试总结
    print(f"\n{'='*50}")
    print("测试总结")
    print(f"{'='*50}")

    success_count = sum(1 for result in test_results if result['success'])
    total_count = len(test_results)

    print(f"总测试数量: {total_count}")
    print(f"成功数量: {success_count}")
    print(f"失败数量: {total_count - success_count}")
    print(f"成功率: {(success_count/total_count)*100:.1f}%")

    if success_count > 0:
        print(f"\n平均求解时间: {total_solve_time/success_count:.4f}秒")
        print(f"平均步数: {total_steps/success_count:.1f}步")

    print(f"\n详细结果:")
    print(f"{'地图名称':<15} {'状态':<8} {'求解时间':<10} {'步数':<8}")
    print("-" * 50)

    for result in test_results:
        status = "[OK]" if result['success'] else "[FAIL]"
        time_str = f"{result['time']:.4f}s" if result['success'] else "-"
        steps_str = f"{result['steps']}步" if result['success'] else "-"
        print(f"{result['name']:<15} {status:<8} {time_str:<10} {steps_str:<8}")

    print(f"{'='*50}\n")

    return success_count == total_count

if __name__ == "__main__":
    success = main()
    sys.exit(0 if success else 1)
