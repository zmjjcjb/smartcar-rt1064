# RT1064 麦轮智能车工程

## 项目简介

基于NXP i.MX RT1064的麦克纳姆轮全向移动智能车控制程序，用于第21届全国大学生智能汽车竞赛人工智能视觉组。

## 硬件配置

- **主控**: RT1064 (逐飞核心板)
- **电机**: RC380 直流有刷电机 × 4
- **驱动**: DRV8701E × 4
- **编码器**: 1024线增量式编码器 × 4
- **底盘**: 麦克纳姆轮 × 4

## 目录结构

```
RT1064_Mecanum_Car/
├── include/              # 头文件
│   ├── common.h          # 通用定义
│   ├── motor.h           # 电机控制
│   ├── encoder.h         # 编码器读取
│   └── mecanum.h         # 麦轮运动学
├── src/                  # 源文件
│   ├── motor.c           # 电机控制实现
│   ├── encoder.c         # 编码器实现
│   ├── mecanum.c         # 麦轮运动学实现
│   └── main.c            # 主程序
├── drivers/              # 逐飞库
│   └── SeekFree_RT1064_Library/
├── project/              # Keil工程
│   ├── rt1064.uvprojx    # 工程文件
│   ├── setup_keil.bat    # 工程配置脚本
│   └── KEIL_SETUP.md     # 配置说明
└── README.md             # 本文件
```

## 快速开始

### 1. 环境准备

1. 安装 Keil MDK v5.33 或更高版本
2. 安装 NXP.MIMXRT1064_DFP 器件包
3. 逐飞库已集成在 `drivers/SeekFree_RT1064_Library/` 目录

### 2. 工程配置

**方法一：使用配置脚本（推荐）**
```bash
cd project
setup_keil.bat
```

**方法二：手动配置**
1. 打开 Keil MDK
2. 打开工程：`project/rt1064.uvprojx`
3. 添加源文件到工程：
   - `src/main.c`
   - `src/motor.c`
   - `src/encoder.c`
   - `src/mecanum.c`
4. 配置头文件路径：
   - `../include`
   - `../drivers/SeekFree_RT1064_Library/libraries/zf_common`
   - `../drivers/SeekFree_RT1064_Library/libraries/zf_driver`
   - `../drivers/SeekFree_RT1064_Library/libraries/zf_device`
   - `../drivers/SeekFree_RT1064_Library/libraries/sdk`
5. 编译工程

**详细配置说明**: 参见 `project/KEIL_SETUP.md`

### 3. 接线检查

| 功能 | RT1064引脚 | DRV8701E引脚 |
|------|------------|--------------|
| 左前PWM | D13 | PWM |
| 右前PWM | D12 | PWM |
| 左后PWM | D15 | PWM |
| 右后PWM | D14 | PWM |
| 左前IN1 | D0 | IN1 |
| 左前IN2 | D1 | IN2 |
| 右前IN1 | D2 | IN1 |
| 右前IN2 | D3 | IN2 |
| 左后IN1 | D4 | IN1 |
| 左后IN2 | D5 | IN2 |
| 右后IN1 | D6 | IN1 |
| 右后IN2 | D7 | IN2 |

| 功能 | RT1064引脚 | 编码器 |
|------|------------|--------|
| 左前A相 | C0 | A相 |
| 左前B相 | C1 | B相 |
| 右前A相 | C2 | A相 |
| 右前B相 | C24 | B相 |
| 左后A相 | C3 | A相 |
| 左后B相 | C25 | B相 |
| 右后A相 | B18 | A相 |
| 右后B相 | B19 | B相 |

### 4. 调试串口

- 串口: UART_1
- 波特率: 115200
- 按键控制:
  - `w`: 前进
  - `s`: 后退
  - `a`: 左平移
  - `d`: 右平移
  - `q`: 左旋转
  - `e`: 右旋转
  - `空格`: 停止

## 调试步骤

1. **单电机测试**: 先测试单个电机转向和编码器
2. **四电机测试**: 测试所有电机同步转动
3. **直线行走**: 测试前进是否走直线
4. **全向移动**: 测试各个方向移动
5. **PID调参**: 调整速度环PID参数

## PID参数调整

默认PID参数:
- Kp = 2.0
- Ki = 0.5
- Kd = 0.1

调整方法:
1. 先调Kp，从小到大，直到电机响应快速且无振荡
2. 再调Ki，消除稳态误差
3. 最后调Kd，抑制超调

## 注意事项

1. **电源**: DRV8701E需要9V电源，确保电源充足
2. **接线**: 检查所有接线，避免短路
3. **编码器方向**: 如果编码器值反向，交换A/B相接线
4. **电机转向**: 如果电机转向与预期相反，交换IN1/IN2接线
5. **安全**: 调试时请将车架起，避免车轮着地

## 后续开发

- [ ] 位置环PID控制
- [ ] 路径规划模块
- [ ] 图像识别模块
- [ ] 推箱子算法