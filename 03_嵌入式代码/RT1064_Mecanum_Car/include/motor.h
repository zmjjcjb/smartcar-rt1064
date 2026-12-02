/**
 * @file    motor.h
 * @brief   电机控制模块
 * @note    DRV8701E驱动芯片控制
 */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "common.h"

// ============================================
// DRV8701E 引脚定义 - 方向控制 (GPIO)
// ============================================
// 左前电机
#define MOTOR_FL_IN1_PIN    D0
#define MOTOR_FL_IN2_PIN    D1

// 右前电机
#define MOTOR_FR_IN1_PIN    D2
#define MOTOR_FR_IN2_PIN    D3

// 左后电机
#define MOTOR_RL_IN1_PIN    D4
#define MOTOR_RL_IN2_PIN    D5

// 右后电机
#define MOTOR_RR_IN1_PIN    D6
#define MOTOR_RR_IN2_PIN    D7

// ============================================
// PWM通道定义 - 速度控制
// ============================================
// 注意: 同一MODULE的通道频率必须一致
#define MOTOR_FL_PWM_CH     PWM1_MODULE0_CHB_D13
#define MOTOR_FR_PWM_CH     PWM1_MODULE0_CHA_D12
#define MOTOR_RL_PWM_CH     PWM1_MODULE1_CHB_D15
#define MOTOR_RR_PWM_CH     PWM1_MODULE1_CHA_D14

// ============================================
// 函数声明
// ============================================

/**
 * @brief   电机初始化
 * @note    初始化GPIO方向控制引脚和PWM输出
 */
void motor_init(void);

/**
 * @brief   设置单个电机速度
 * @param   motor_id    电机编号 (MOTOR_FL/FR/RL/RR)
 * @param   speed       速度值 (-1000 ~ +1000)
 *                      正值: 正转
 *                      负值: 反转
 *                      0:   停止/刹车
 */
void motor_set_speed(uint8 motor_id, int16 speed);

/**
 * @brief   获取电机PWM值
 * @param   motor_id    电机编号
 * @return  当前PWM值 (-1000 ~ +1000)
 */
int16 motor_get_speed(uint8 motor_id);

/**
 * @brief   所有电机停止
 */
void motor_stop_all(void);

/**
 * @brief   所有电机刹车
 */
void motor_brake_all(void);

#endif /* __MOTOR_H__ */