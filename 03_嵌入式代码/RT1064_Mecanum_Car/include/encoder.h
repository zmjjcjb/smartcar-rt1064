/**
 * @file    encoder.h
 * @brief   编码器模块
 * @note    逐飞库 QTIMER 正交解码
 */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "common.h"

// ============================================
// 编码器参数
// ============================================
#define ENCODER_LINES       1024        // 编码器线数
#define ENCODER_PPR         (ENCODER_LINES * 4)  // 正交解码每转脉冲数 (4倍频)

// ============================================
// 数据结构
// ============================================
typedef struct {
    int32 count;            // 累计脉冲数
    int16 speed;            // 当前速度 (脉冲/周期)
    int32 total_count;      // 总累计脉冲数
} encoder_data_t;

// ============================================
// 函数声明
// ============================================

/**
 * @brief   编码器初始化
 * @note    初始化4个QTIMER正交解码通道
 */
void encoder_init(void);

/**
 * @brief   获取编码器脉冲数
 * @param   motor_id    电机编号 (MOTOR_FL/FR/RL/RR)
 * @return  上次清除后的脉冲数 (有符号，正负表示方向)
 */
int16 encoder_get_count(uint8 motor_id);

/**
 * @brief   清除编码器计数
 * @param   motor_id    电机编号
 */
void encoder_clear_count(uint8 motor_id);

/**
 * @brief   获取编码器累计值
 * @param   motor_id    电机编号
 * @return  累计脉冲数
 */
int32 encoder_get_total(uint8 motor_id);

/**
 * @brief   清除所有编码器累计值
 */
void encoder_clear_all(void);

/**
 * @brief   更新所有编码器速度 (在定时器中断中调用)
 * @note    建议调用周期: 10ms
 */
void encoder_update_speed(void);

/**
 * @brief   获取电机速度
 * @param   motor_id    电机编号
 * @return  速度值 (脉冲/周期)
 */
int16 encoder_get_speed(uint8 motor_id);

#endif /* __ENCODER_H__ */