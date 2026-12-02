# -*- coding: utf-8 -*-
"""
A*算法测试脚本
"""
import os
import time
from auto_sokoban import MapParser, SokobanGame, AStarSolver

def test_astar_solving():
    """测试A*算法求解"""
    print("=" * 50)
    print("A*算法求解测试")
    print("=" * 50)

    # 官方地图文件路径
    map_dir = r"C:\Users\123\Desktop\智能车\第二十一届全国大学生智能汽车竞赛智能视觉组调试环境搭建软件\上位机\SmartCar_VR_V1.3\map_file"

    # 地图文件列表
    map_files = [
        os.path.join(map_dir, "map1.txt"),
        os.path.join(map_dir, "map2.txt"),
        os.path.join(map_dir, "map3.txt")
    ]

    for map_file in map_files:
        if os.path.exists(map_file):
            print(f"\n测试地图: {os.path.basename(map_file)}")
            print("-" * 50)
            try:
                # 解析地图
                map_data = MapParser.parse_map_file(map_file)
                game = SokobanGame(map_data)

                boxes = game.find_boxes()
                targets = game.find_targets()
                print(f"箱子数量: {len(boxes)}, 目标数量: {len(targets)}")

                # 创建求解器
                solver = AStarSolver(game)

                # 求解
                print("开始A*算法求解...")
                solve_start = time.time()

                solution = solver.solve()

                solve_time = time.time() - solve_start

                if solution:
                    print(f"[OK] 找到解决方案！")
                    print(f"求解时间: {solve_time:.4f}秒")
                    print(f"最优步数: {len(solution)}")
                else:
                    print(f"[FAIL] 未找到解决方案")

            except Exception as e:
                print(f"[FAIL] 测试失败: {e}")
                import traceback
                traceback.print_exc()
        else:
            print(f"[WARN] 地图文件不存在: {map_file}")

if __name__ == "__main__":
    test_astar_solving()
