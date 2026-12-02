# 智能车竞赛 - 项目指南

## 项目概述

第21届全国大学生智能汽车竞赛"人工智能视觉组"推箱子解决方案。

核心系统: 双摄像头（地图识别 + 图案识别）+ RT1064 MCU + 麦轮底盘

## 技术栈

- **语言**: Python 3.7+
- **GUI**: Pygame
- **算法**: A*路径规划 (曼哈顿距离启发式)
- **目标平台**: 智能车竞赛 RT1064 MCU

## 项目结构

```
智能车/
├── 01_文档/                    # 项目文档
├── 02_仿真代码/                # Python仿真 + A*求解器
│   ├── sokoban_solver.py      # 主程序 - A*求解器 + Pygame界面
│   ├── auto_sokoban.py        # 自动求解版本
│   ├── smart_car_sokoban_vr.py# 虚实结合版本 (Apriltag)
│   ├── sokoban_optimized.py   # 优化版本
│   ├── sokoban_fast.py        # 快速版本
│   ├── sokoban_map_only.py    # 地图可视化
│   ├── compare_algorithms.py  # 算法对比测试
│   └── test_*.py              # 测试文件
├── 03_嵌入式代码/              # C语言 MCU代码
│   └── RT1064_Mecanum_Car/    # 麦轮车控制
│       ├── src/               # main.c, motor.c, encoder.c, vision.c
│       ├── include/           # 头文件
│       └── project/           # Keil工程文件 (.uvprojx)
├── 04_视觉识别/                # OpenART Mini视觉
│   ├── camera1_map.py         # 摄像头1: 地图识别
│   └── camera2_pattern.py     # 摄像头2: 图案识别
├── 05_比赛资料/                # 比赛资料 + 数据集
│   └── RT1064_Library_Temp/   # RT1064 MCU库文件
└── .learnings/                # 学习记录
```

## 运行方式

```bash
# 安装依赖
pip install pygame

# 运行主程序
cd 02_仿真代码
python sokoban_solver.py

# 运行自动求解
python auto_sokoban.py

# 运行测试
python test_astar.py

# 嵌入式编译: 用 Keil MDK 打开 03_嵌入式代码/RT1064_Mecanum_Car/project/rt1064.uvprojx
# 烧写: J-Link 连接 RT1064 后在 Keil 中 Download
```

## 核心类

### 仿真层
- **SokobanGame**: 游戏引擎 - 地图管理、移动控制、状态检测
- **AStarSolver**: A*求解器 - 状态空间搜索、启发式计算
- **TileType**: 地图元素枚举 (EMPTY, WALL, BOX, TARGET, PLAYER)

### 嵌入式层
- **main.c**: 状态机主循环
- **motor.c / mecanum.c**: 麦轮电机控制
- **encoder.c**: 编码器读取
- **vision.c**: 视觉数据处理（UART接收OpenART Mini数据）

### 视觉层
- **camera1_map.py**: 摄像头1地图识别（OpenART Mini）
- **camera2_pattern.py**: 摄像头2图案识别（OpenART Mini）

## 开发规范

- 代码注释使用中文
- 文件命名使用 snake_case
- 关卡数据格式: 二维列表，元素为整数 (0=空, 1=墙, 2=箱子, 3=目标, 4=玩家)
- 状态表示: `(player_pos, frozenset(box_positions))`

## 双摄像头架构

- 摄像头1: 地图识别 → 生成地图数据 → 送入A*求解
- 摄像头2: 图案识别 → 识别目标/箱子位置
- 通信协议: UART (OpenART Mini → RT1064)
- 数据格式: 见 `04_视觉识别/` 下的Python文件

## 常用命令

```bash
# 查看待处理学习记录
grep -h "Status\*\*: pending" .learnings/*.md | wc -l

# 查看高优先级错误
grep -B5 "Priority\*\*: high" .learnings/ERRORS.md

# 运行特定测试
cd 02_仿真代码
python test_astar.py
```
