# 第21届智能车竞赛 OpenART Mini 多目标检测训练教程

> **来源**: 逐飞科技官方教程
> **原文链接**: https://mp.weixin.qq.com/s/Z4wI579RW-HyUUFKqG8q4w
> **资料下载**: https://pan.baidu.com/s/1EaHbtiiy0zJTN2bIdIjWpw (提取码: ciwu)

---

## 前言

本教程完整整理了 OpenART Mini 多目标检测的实现流程，涵盖：**图像标注 → 数据集创建 → 模型训练 → 模型导出 → 在 OpenART 上部署运行**。适用于第21届智能车竞赛智能视觉组的图案分类推箱子任务。

---

## 一、软件安装

### 1.1 Python 安装

> ⚠️ **必须安装 Python 3.10.x 版本**

1. 解压 `03 所需文件.7z`，包含以下内容：
   - `object_file` — 目标检测所需文件
   - `OpenART mini tflite 目标检测` — OpenART Mini 测试例程
   - `openmv-ide-windows-2.9.7.exe` — OpenMV IDE 安装包
   - `python-3.10.7-amd64.exe` — Python 安装包

2. 双击 `python-3.10.7-amd64.exe` 安装
3. **勾选最下方两个框**（Add to PATH），点击自定义安装
4. 修改安装路径，点击 Install
5. 安装完成后验证：`Win+R` → 输入 `cmd` → 输入 `python` → 看到 `Python 3.10.7` 即成功

### 1.2 OpenMV IDE 安装

- 双击 `openmv-ide-windows-2.9.7.exe` 安装
- ⚠️ **务必使用资料包中的安装包**，如已安装过需卸载后重装

### 1.3 移动文件夹

将 `object_file` 文件夹整体移动到 **全英文路径** 下（如 `D:\object_file`）。

文件夹内容：
| 文件夹 | 说明 |
|--------|------|
| `car_data` | 已标记好的数据集（用于测试，实际需自行拍摄标记） |
| `label_img` | 图片标注工具 |
| `yolo3_smartcar` | 模型训练和导出脚本 |

---

## 二、标记图片

> ⚠️ 必须先完成 1.3 移动文件夹步骤

### 2.1 打开图片

1. 进入 `object_file/label_img` 文件夹
2. 找到 `mainUI.exe`，双击运行

### 2.2 创建工程

1. 点击左上角 **文件 → 新建工程**
2. 输入工程名，保存
3. 弹出设置窗口，选择右侧 **User Define Objects**
4. **输入目标类名**（如比赛需要的10类动漫角色）：
   ```
   mickey_mouse, pikachu, spongebob, pleasant_sheep, donald_duck, 
   nezha, big_head_son, gg_bond, calabash_brothers, grey_wolf
   ```
5. 点击 OK

### 2.3 导入图片

1. 点击左上角 **导入 → 打开图片文件夹**
2. 选择包含待标注图片的文件夹
3. 图片导入后在软件中显示

### 2.4 标记图片

1. **鼠标左键框选**目标位置：点击左上角 → 拖动到右下角 → 松开
2. 弹出类别提示，选择对应类别
3. 依次框选图片中所有需要检测的目标
4. 点击下一张图片继续标记

> ⚠️ **至少标记 30 张图片**，否则后续训练会报错！

### 2.5 保存数据集

1. 标记完成后，点击右上角 **导出数据集 → 保存 VOC 文件**
2. 输入文件名，保存（生成压缩包）
3. 将压缩包解压到 `object_file/yolo3_smartcar` 文件夹中
4. 解压后包含：原图像文件 + 标记文件（XML格式）

---

## 三、训练模型

> ⚠️ 必须先完成 1.3 移动文件夹步骤

### 3.1 安装 Python 依赖库

1. 进入 `yolo3_smartcar` 文件夹
2. **Shift + 右键** → 打开 PowerShell 窗口
3. 输入命令：

```bash
pip install -r .\requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple
```

4. 等待安装完成

### 3.2 准备训练数据

#### 3.2.1 放入数据文件

1. 将 `car_data/smartcar` 文件夹复制到 `yolo3_smartcar` 文件夹中

#### 3.2.2 配置训练路径

1. 打开 `yolo3_smartcar` 文件夹中的 `config.cfg` 文件
2. 修改数据集路径为实际路径
3. 修改训练的 **类别数量** 和 **类别名称**：
   ```
   classes = 10
   labels = mickey_mouse, pikachu, spongebob, pleasant_sheep, donald_duck, 
            nezha, big_head_son, gg_bond, calabash_brothers, grey_wolf
   ```
4. 保存文件

#### 3.2.3 生成训练集和测试集

```bash
python .\voc_convertor.py
```

看到提示信息即成功。

#### 3.2.4 聚类整合训练集

```bash
python .\kmeans.py
```

输出训练集的聚类程度。

### 3.3 开始训练

```bash
python .\train.py
```

- 等待训练完成
- 当 loss 趋于稳定时会自动提前退出
- 训练完成后生成两个文件：
  - `yolo3_iou_smartcar_final.tflite` — 最终模型
  - 训练日志文件

### 3.4 验证模型

#### 查看准确度

```bash
python .\evaluate.py
```

生成准确度图表。

#### 测试检测效果

```bash
python detect.py -model yolo3_iou_smartcar_final.tflite -image test.jpg
```

生成目标检测后的标注图。

---

## 四、在 OpenART Mini 上部署

### 4.1 准备 SD 卡

将以下文件放入 SD 卡根目录：
- `yolo3_iou_smartcar_final.tflite` — 训练好的模型
- `labels.txt` — 标签文件（每行一个类别名）

### 4.2 OpenART Mini 识别代码

```python
import pyb
import sensor, image, time, math
import os, tf

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)  # 320x240
sensor.set_brightness(2000)
sensor.skip_frames(time=20)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(True, (0, 0x80, 0))
clock = time.clock()

# 加载模型和标签
net_path = "yolo3_iou_smartcar_final.tflite"
labels = [line.rstrip() for line in open("/sd/labels.txt")]
net = tf.load(net_path, load_to_fb=True)

while(True):
    img = sensor.snapshot()

    # 检测图像中的矩形区域
    for r in img.find_rects(threshold=50000):
        img.draw_rectangle(r.rect(), color=(255, 0, 0))
        img1 = img.copy(1, 1, r.rect())

        # 使用 TFLite 模型进行分类
        for obj in tf.classify(net, img1, min_scale=1.0, scale_mul=0.5,
                                x_overlap=0.0, y_overlap=0.0):
            print("**********\nTop 1 Detections at [x=%d,y=%d,w=%d,h=%d]" % obj.rect())
            sorted_list = sorted(zip(labels, obj.output()),
                               key=lambda x: x[1], reverse=True)
            for i in range(1):
                print("%s = %f" % (sorted_list[i][0], sorted_list[i][1]))
```

### 4.3 通过 UART 发送结果给 RT1064

```python
# 在识别代码中添加 UART 通信
uart = pyb.UART(3, 115200, timeout_char=1000)

# 在分类结果处添加发送逻辑
result = "%d:%s:%.2f\n" % (class_id, sorted_list[0][0], sorted_list[0][1])
uart.write(result)
```

---

## 五、RT1064 端接收代码

```c
// UART 接收识别结果
void UART_Receive_Handler(void)
{
    // 解析格式: "class_id:class_name:confidence\n"
    // 例如: "1:pikachu:0.95"
    if (sscanf(buffer, "%d:%[^:]:%f", &class_id, class_name, &confidence) == 3)
    {
        // 记录识别结果
        last_recognition.class_id = class_id;
        strcpy(last_recognition.class_name, class_name);
        last_recognition.confidence = confidence;
        last_recognition.valid = 1;
    }
}
```

---

## 六、关键命令速查

| 步骤 | 命令 |
|------|------|
| 安装依赖 | `pip install -r .\requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple` |
| 转换数据集 | `python .\voc_convertor.py` |
| 聚类整合 | `python .\kmeans.py` |
| 开始训练 | `python .\train.py` |
| 验证准确度 | `python .\evaluate.py` |
| 测试检测 | `python detect.py -model yolo3_iou_smartcar_final.tflite -image test.jpg` |

---

## 七、注意事项

1. **Python 版本**：必须使用 3.10.x
2. **路径要求**：所有文件路径必须为 **全英文**
3. **最少标注量**：至少标注 **30 张图片**
4. **模型格式**：导出为 `.tflite` 量化格式，适配 OpenART Mini
5. **数据集**：比赛数据集共 10 类、1571 张图片，需用官方数据集替换测试图片
6. **SD 卡**：模型和标签文件需放入 SD 卡根目录

---

## 八、数据集类别对照表

| 编号 | 中文名 | 英文名 | 文件夹名 | 数量 |
|------|--------|--------|----------|------|
| 0 | 米老鼠 | mickey mouse | 00mickey_mouse | 159 |
| 1 | 皮卡丘 | pikachu | 01pikachu | 155 |
| 2 | 海绵宝宝 | spongebob squarepants | 02spongebob_squarepants | 163 |
| 3 | 喜羊羊 | pleasant sheep | 03pleasant_sheep | 157 |
| 4 | 唐老鸭 | donald duck | 04donald_duck | 161 |
| 5 | 哪吒 | nezha | 05nezha | 151 |
| 6 | 大头儿子 | big head son | 06big_head_son | 153 |
| 7 | 猪猪侠 | gg bond | 07gg_bond | 154 |
| 8 | 葫芦娃 | calabash brothers | 08calabash_brothers | 150 |
| 9 | 灰太狼 | grey wolf | 09grey_wolf | 168 |

---

*教程整理完成 — 2026-06-04*
