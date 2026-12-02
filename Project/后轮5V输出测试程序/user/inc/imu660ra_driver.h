/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          imu660ra_driver
 * 功能描述          IMU660RA 陀螺仪+加速度计驱动封装: 初始化、自带滤波、PIT定时读取
 *
 * 硬件接线 (默认 SPI-4):
 *   模块引脚            单片机引脚
 *   SCL/SPC             C23  (SPI4_SCK)
 *   SDA/SDI             C22  (SPI4_MOSI)
 *   SA0/SDO             C21  (SPI4_MISO)
 *   CS                  C20  (GPIO)
 *   VCC                 3.3V
 *   GND                 GND
 *
 * 使用方法:
 *   1. 调用 imu660ra_driver_init() 初始化 (自动加载内置滤波配置)
 *   2. PIT 中断中自动调用 imu660ra_driver_read() 更新数据
 *   3. 直接读取全局变量 imu660ra_gyro_x/y/z 和 imu660ra_acc_x/y/z
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 开发环境          MDK 5.33
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-04        Claude Code        first version: IMU660RA filter-enabled driver
 ********************************************************************************************************************/

#ifndef _imu660ra_driver_h_
#define _imu660ra_driver_h_

#include "zf_common_typedef.h"

/*============================================================================
 * 配置宏
 *============================================================================*/

/** @brief PIT 定时读取周期 (毫秒), 推荐 1~10ms */
#define IMU660RA_DRIVER_PIT_PERIOD_MS   (5)

/** @brief PIT 通道 (勿修改, 需与 isr.c 保持一致) */
#define IMU660RA_DRIVER_PIT_CH          (PIT_CH0)

/*============================================================================
 * 外部数据变量 (来自 zf_device_imu660ra, PIT ISR 中自动更新)
 *============================================================================*/

/** @brief 陀螺仪原始数据 (角速度): x=横滚, y=俯仰, z=偏航
 *         转换为 °/s: value / 16.4 (2000dps 量程) */
extern volatile int16 imu660ra_gyro_x, imu660ra_gyro_y, imu660ra_gyro_z;

/** @brief 加速度计原始数据: x, y, z
 *         转换为 g(m/s²): value / 4096 (8g 量程)
 *         volatile: ISR 写入, 主循环读取, 防止编译器寄存器缓存 */
extern volatile int16 imu660ra_acc_x, imu660ra_acc_y, imu660ra_acc_z;

/** @brief 转换因子: [0]=加速度, [1]=陀螺仪 */
extern float imu660ra_transition_factor[2];

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化 IMU660RA 并启动 PIT 定时读取
 * @return uint8  0=成功, 1=失败 (未检测到 IMU 或初始化出错)
 * @note   调用前需先执行 clock_init() 和 interrupt_global_enable()
 *         初始化成功后自动启动 PIT 定时器, 周期为 IMU660RA_DRIVER_PIT_PERIOD_MS ms
 */
uint8   imu660ra_driver_init           (void);

/**
 * @brief  读取 IMU660RA 加速度和陀螺仪数据
 * @note   由 PIT ISR 自动调用, 用户通常不需要手动调用
 *         读取结果存入 imu660ra_acc_x/y/z 和 imu660ra_gyro_x/y/z
 */
void    imu660ra_driver_read           (void);

/**
 * @brief  读取 IMU660RA 加速度数据 (仅加速度)
 * @note   通常使用 imu660ra_driver_read() 同时读取两者更高效
 */
void    imu660ra_driver_read_acc       (void);

/**
 * @brief  读取 IMU660RA 陀螺仪数据 (仅角速度)
 */
void    imu660ra_driver_read_gyro      (void);

/*============================================================================
 * 数据转换宏 (原始值 → 物理单位)
 *============================================================================*/

/** @brief 加速度计原始值 → g (m/s²) */
#define IMU660RA_ACC_TO_G(raw)          ((float)(raw) / imu660ra_transition_factor[0])

/** @brief 陀螺仪原始值 → °/s (度/秒) */
#define IMU660RA_GYRO_TO_DPS(raw)       ((float)(raw) / imu660ra_transition_factor[1])

#endif /* _imu660ra_driver_h_ */
