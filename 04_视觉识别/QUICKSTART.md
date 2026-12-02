# OpenART Mini 地图识别快速指南

## 颜色识别说明

本程序识别以下颜色并转换为地图字符：

| 颜色 | 地图字符 | 含义 | 视觉效果 |
|------|----------|------|----------|
| 黄色 | `$` | 目标方块 | 金黄色方块 |
| 紫色 | `.` | 目的地 | 紫色圆点 |
| 青色 | `@` | 车头 | 青色/Cyan色块 |
| 绿色 | `&` | 车尾 | 绿色色块 |
| 深灰/黑 | `#` | 围墙 | 深色墙壁 |
| 浅色/白 | `-` | 空地 | 浅色背景 |

## 输出格式示例

```
################
#-#------------#
#-.------#####-#
##$###---#---#-#
#----#---#.#-#-#
#----#####.#-#-#
#-------$--$-#-#
#-----------##-#
#--------------#
#-----####-----#
#--------------#
################
```

其中：
- `$` = 黄色目标方块
- `.` = 紫色目的地
- `@` = 青色车头
- `&` = 绿色车尾

## 使用步骤

### 1. 校准颜色阈值

```bash
# 在OpenMV IDE中运行校准工具
# 将摄像头依次对准各种颜色元素
python threshold_calibrator.py
```

查看LAB值，修改 `camera1_map.py` 中的 `THRESHOLDS` 字典。

### 2. 测试地图识别

```bash
# 在OpenMV IDE中运行主程序
python camera1_map.py
```

将摄像头对准屏幕，观察：
- 绿色矩形框：检测到的屏幕区域
- 绿色网格线：16×12网格划分
- 图像上方显示FPS

### 3. UART通信测试

向 OpenART Mini 发送命令：
- `SCAN` — 发送完整地图数据
- `SHOW` — 仅打印地图（调试用）

## RT1064端使用

```c
#include "vision.h"

// 初始化
vision_init();

// 请求地图扫描
vision_request_map();

// 地图就绪回调
void vision_on_map_ready(void)
{
    // 获取小车位置
    uint8_t head_row = vision_get_player_head_row();
    uint8_t head_col = vision_get_player_head_col();

    // 获取小车朝向 (通过车头和车尾位置计算)
    // 车头在车尾上方 = 朝上
    // 车头在车尾下方 = 朝下
    // 车头在车尾左边 = 朝左
    // 车头在车尾右边 = 朝右

    // 查找黄色方块
    uint8_t boxes[10][2];
    uint8_t box_count = vision_find_boxes(boxes, 10);

    // 查找紫色目的地
    uint8_t targets[10][2];
    uint8_t target_count = vision_find_targets(targets, 10);

    // 使用这些数据进行推箱子规划...
}
```

## 调试技巧

1. **颜色识别不准**：重新运行 `threshold_calibrator.py` 校准
2. **屏幕检测不到**：确保摄像头能看到屏幕的黄色边框
3. **网格偏移**：调整 `detect_screen_roi()` 中的比例参数
4. **UART通信问题**：检查波特率是否为115200

## 文件说明

| 文件 | 功能 |
|------|------|
| `camera1_map.py` | 主程序 - 地图识别 |
| `threshold_calibrator.py` | 颜色阈值校准工具 |
| `overhead_map_detector.py` | 旧版本程序（可参考） |

## 相关文件

- `03_嵌入式代码/RT1064_Mecanum_Car/include/vision.h` - RT1064端头文件
- `03_嵌入式代码/RT1064_Mecanum_Car/src/vision.c` - RT1064端实现
