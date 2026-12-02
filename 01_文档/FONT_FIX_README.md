# 字体修复说明

## 问题
程序中的中文文字显示为方块（乱码），这是因为默认字体不支持中文。

## 解决方案
修改代码，自动检测并加载系统中文字体：

### 支持的字体
程序会按顺序尝试加载以下Windows中文字体：
1. **simhei.ttf** - 黑体 ✓ (已加载成功)
2. **simsun.ttc** - 宋体
3. **msyh.ttc** - 微软雅黑
4. **simkai.ttf** - 楷体

### 代码修改
```python
# 尝试加载支持中文的字体
chinese_fonts = [
    "C:/Windows/Fonts/simhei.ttf",  # 黑体
    "C:/Windows/Fonts/simsun.ttc",  # 宋体
    "C:/Windows/Fonts/msyh.ttc",    # 微软雅黑
    "C:/Windows/Fonts/simkai.ttf",  # 楷体
]

for font_path in chinese_fonts:
    if os.path.exists(font_path):
        try:
            font = pygame.font.Font(font_path, 24)
            small_font = pygame.font.Font(font_path, 18)
            print(f"成功加载字体: {font_path}")
            break
        except Exception as e:
            continue
```

### 容错处理
如果中文字体加载失败，程序会自动切换到英文显示：
- 标题: "SmartCar Sokoban - A* Algorithm"
- 状态: "Status: Solving..."
- 操作: "SPACE:Auto N:Next P:Prev R:Reset"

## 测试结果
```
成功加载字体: C:/Windows/Fonts/simhei.ttf
```

现在程序应该能正常显示中文了！

## 如果仍然有问题

### 检查字体文件是否存在
```bash
# 检查黑体是否存在
dir C:\Windows\Fonts\simhei.ttf

# 检查微软雅黑是否存在
dir C:\Windows\Fonts\msyh.ttc
```

### 手动指定字体路径
如果系统字体路径不同，可以修改代码中的字体路径：
```python
chinese_fonts = [
    "你的字体路径/simhei.ttf",
    # ... 其他字体
]
```

### 安装中文字体
如果系统中没有中文字体，可以：
1. 从网上下载中文字体（如思源黑体）
2. 放入项目目录
3. 修改代码指向该字体文件

## 运行程序
```bash
python sokoban_map_only.py
```

现在应该能正常显示中文界面了！
