# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 本目录范围

本目录中的当前工作目标是 `camera1_map.py`：运行在左侧 OpenART Mini 上，负责把俯视棋盘图像识别为 12×16 地图，并通过 UART 发给 MCU。除非用户明确要求，不要把改动同步到其它备份脚本或上级仓库中的视觉脚本。

这是设备端 MicroPython 脚本，不是桌面 Python 应用。`sensor`、`image`、`machine.UART` 由 OpenART 固件提供，不能用 CPython 直接执行。

## 常用检查与运行

本目录没有构建系统、依赖清单、lint 配置或自动化测试。可在桌面端执行无副作用的 CPython 语法检查（只检查语法，不导入硬件模块）：

```bash
python -c "from pathlib import Path; p=Path('camera1_map.py'); compile(p.read_text(encoding='utf-8'), str(p), 'exec'); print('syntax ok')"
```

没有“运行单个测试”的命令；行为验证必须把脚本放到 OpenART Mini 的 MicroPython 环境中运行。此目录未记录命令行上传方式，使用实际 OpenART 开发工具部署，不要编造上传命令。

硬件联调的最小验收：

1. 设备启动后，UART2（9600 baud）应输出 `@BOOT\r\n`。
2. MCU 发送单字节 `0x01`，摄像头先回复 `@ACK\r\n`，识别当前帧后发送 `@S`、12 行地图、`@E`；每行都有 `@` 前缀和 `\r\n`，地图正文恰为 16 个字符。
3. 首次扫描后发送单字节 `0x02`，应回复 ACK 并重发缓存地图，不重新识别图像。
4. 尚无缓存地图时发送 `0x02`，应返回 `@ERR\r\n`。

## 整体架构

`camera1_map.py` 是单文件、顶层启动的事件循环，导入文件即初始化硬件并进入 `while True`，没有 `main()` 或 `if __name__ == '__main__'`。

数据流如下：

```text
QVGA RGB565 图像
  → 固定棋盘四角附近做 ±3 px 墙内边界对齐
  → 更新四边形透视系数
  → 将 12×16 单元格中心反投影到原图
  → 每格中心采样 5×5 像素并把 RGB 手工转换为 LAB
  → 像素分类与多数投票
  → 边界强制为墙、指定格强制为空地
  → 缓存 game_map
  → UART @ 行协议发送给 MCU
```

### 摄像头与标定

- 图像格式为 RGB565、分辨率为 QVGA、帧率设置为 60。
- 自动增益和自动白平衡关闭；亮度、增益上限、翻转设置均是当前标定的一部分。
- `FIXED_CORNERS` 按 TL、TR、BR、BL 排列，是透视映射基准。
- `auto_align_corners()` 只在固定角点周围 `ALIGN_RADIUS` 范围内寻找墙的内边界；找不到时回退到固定坐标。
- `compute_perspective_coeffs()` 和 `map_uv_to_src()` 把归一化棋盘坐标映射回源图，不会生成完整的透视校正图像。

修改摄像头参数、四角坐标或 LAB 阈值时应视为一次重新标定；不要顺手格式化或“优化”这些经验值。`game_map[4][1] = EMPTY` 是现有场地特例，除非确认物理地图已变化，否则保留。

### 分类与地图生成

地图内部值和串口字符为：

| 值 | 含义 | 字符 |
|---:|------|------|
| 0 | 空地 | `-` |
| 1 | 墙 | `#` |
| 2 | 箱子 | `$` |
| 3 | 目标 | `.` |
| 4 | 炸弹 | `*` |

`classify_pixel()` 的实际优先级是目标 → 蓝色背景空地 → 黄色箱子 → 炸弹 → 墙 → 空地。`build_map()` 对每格的 25 个样本投票，其中箱子只需至少 1 票即可优先成立，目标和炸弹至少需要 4 票；最后把地图最外圈强制设为墙。

不要根据变量名推断阈值是否生效：部分 `THRESHOLD_*` 常量没有直接用于当前分类路径，当前核心规则还包含 `classify_pixel()` 内的硬编码 LAB 范围。调整识别时必须同时检查分类优先级和单元格投票门槛。

### UART 状态机与协议

- UART：`UART(2, 9600)`。
- `0x01`（SCAN）：识别当前帧、缓存地图并发送。
- `0x02`（RESEND）：只发送最近一次缓存。
- `poll_uart_cmd()` 每次只读取一个字节，并会在判断命令是否合法之前发送 ACK；未知字节也会收到 `@ACK`，随后被忽略。
- `uart_send_line(x)` 的线协议固定为 `@<x>\r\n`。
- 完整地图帧为 `@S\r\n` + 12×（`@` + 16 字符 + `\r\n`）+ `@E\r\n`。

文件头写着“无炸弹版本”，但当前实现仍定义、识别并发送炸弹字符 `*`。修改炸弹逻辑前先与 MCU 接收协议确认；不要仅凭文件头删除该分支。

## 调试开关

- `DEBUG_DRAW=True`：在图像上绘制固定四角、自动对齐四角、状态和 FPS。
- `DEBUG_AUTO_SCAN=False`：开启后每 60 帧在本地重建并打印地图，但不会经 UART 主动发送。
- `SHARPEN=False`：开启的是五点对角均值采样，并非真正锐化；不要被名称误导。
- `DEBUG_DUMP_LAB` 当前没有消费路径。

视觉改动至少核对：四角覆盖棋盘内边界、每行 16 字符、共 12 行、协议包络完整，以及 `0x02` 重发内容与上次扫描一致。