# -*- coding: utf-8 -*-
"""
简单测试脚本 - 测试地图解析和基本功能
"""
import os
from auto_sokoban import MapParser, SokobanGame, AStarSolver

def test_map_parsing():
    """测试地图解析"""
    print("=" * 50)
    print("测试地图解析")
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
            print(f"\n解析地图: {os.path.basename(map_file)}")
            try:
                map_data = MapParser.parse_map_file(map_file)
                print(f"地图尺寸: {len(map_data[0])} x {len(map_data)}")

                game = SokobanGame(map_data)
                print(f"玩家位置: {game.player_pos}")

                boxes = game.find_boxes()
                targets = game.find_targets()
                print(f"箱子数量: {len(boxes)}, 目标数量: {len(targets)}")

                if len(boxes) == len(targets):
                    print("[OK] 地图有效")
                else:
                    print("[FAIL] 箱子和目标数量不匹配")

            except Exception as e:
                print(f"[FAIL] 解析失败: {e}")
                import traceback
                traceback.print_exc()
        else:
            print(f"[WARN] 地图文件不存在: {map_file}")

if __name__ == "__main__":
    test_map_parsing()
