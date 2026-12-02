/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          imu660ra_yaw
 * 功能描述          IMU660RA 偏航角 (Z轴) 计算模块
 *                  - 上电零偏自动校准 (PIT 标志位同步, 200 样本)
 *                  - FIFO 滑动窗口均值滤波 (6 深度, 滚动和递推)
 *                  - 死区阈值抑制 (滤波后角速度低于阈值的强制清零)
 *                  - 二阶梯形积分 → 偏航角
 *
 * 依赖              必须先调用 imu660ra_driver_init() 再调用 imu660ra_yaw_init()
 *
 * 使用方法:
 *   1. imu660ra_driver_init();   // 初始化 IMU + 启动 PIT
 *   2. imu660ra_yaw_init();      // 零偏校准 (约 1 秒, 200 样本 × 5ms)
 *   3. PIT ISR 中自动调用 imu660ra_yaw_update() 更新偏航角
 *   4. 主循环读取 imu660ra_yaw_angle 和 imu660ra_yaw_rate
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 开发环境          MDK 5.33
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-04        Claude Code        first version
 * 2026-07-08        Claude Code        优化: PIT标志位同步校准, 二阶梯形积分, 滚动和FIFO, 死区移至滤波后
 ********************************************************************************************************************/

#ifndef _imu660ra_yaw_h_
#define _imu660ra_yaw_h_

#include "zf_common_typedef.h"

/*============================================================================
 * 配置宏 (可按需调整)
 *============================================================================*/

/** @brief FIFO 滑动窗口深度 (4~8, 不得超过 8)
 *         值越大滤波越平滑, 但响应越慢 */
#define YAW_FIFO_SIZE           6

/** @brief 零偏校准采样数 (200~1000)
 *         采样越多零偏越准, 但校准时间越长
 *         200 样本 × 5ms = 1 秒 */
#define YAW_CALIB_SAMPLES       200

/** @brief 死区阈值 (滤波后陀螺仪原始 LSB)
 *         2000dps 量程: 1 LSB ≈ 0.061 °/s
 *         5 LSB ≈ 0.30 °/s  — 滤波后低于此值的角速度视为静止噪声, 强制清零
 *         注意: 死区在滑动滤波之后判定, 避免噪声导致的"粘滞"死点 */
#define YAW_DEAD_ZONE           5

/*============================================================================
 * 外部数据变量 (PIT ISR 中自动更新)
 *============================================================================*/

/** @brief 偏航角 (°), 积分累加值, 调用 imu660ra_yaw_reset() 可归零 */
extern float imu660ra_yaw_angle;

/** @brief 当前滤波后的 Z 轴角速度 (°/s) */
extern float imu660ra_yaw_rate;

/** @brief Z 轴陀螺仪零偏值 (校准所得) */
extern int16 imu660ra_gyro_z_bias;

/** @brief 采样就绪标志 — 由 imu660ra_yaw_update() 在 ISR 中置 1
 *         校准时用于阻塞同步, 确保每个样本对应一次独立的 PIT 中断 */
extern volatile uint8 imu660ra_yaw_sample_ready;

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  偏航角模块初始化: 采集零偏 → 初始化 FIFO
 * @return uint8  0=成功
 * @note   依赖 imu660ra_driver_init() 已调用 (PIT 需已运行)
 *         校准耗时 ≈ YAW_CALIB_SAMPLES × 5ms (默认 200×5ms = 1s)
 *         使用 PIT 中断标志位同步, 确保采样间隔严格 5ms
 */
uint8   imu660ra_yaw_init(void);

/**
 * @brief  偏航角更新函数 — 由 PIT ISR (PIT_CH0) 调用
 * @note   执行顺序: 置就绪标志 → 减零偏 → FIFO入队(滚动和) → 均值滤波 → 死区清零 → 梯形积分
 *         该函数在 PIT_IRQHandler 中 imu660ra_driver_pit_handler() 之后调用,
 *         确保先读到最新陀螺仪数据再处理
 */
void    imu660ra_yaw_update(void);

/**
 * @brief  获取当前偏航角
 * @return float  偏航角 (°)
 */
float   imu660ra_yaw_get_angle(void);

/**
 * @brief  偏航角归零 + 清空 FIFO
 * @note   如需重新标定参考方向, 调用此函数
 */
void    imu660ra_yaw_reset(void);

#endif /* _imu660ra_yaw_h_ */
