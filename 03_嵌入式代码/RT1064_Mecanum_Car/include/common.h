/**
 * @file    common.h
 * @brief   通用定义和配置
 * @note    麦轮智能车项目 - RT1064平台
 */

#ifndef __COMMON_H__
#define __COMMON_H__

// 包含逐飞库头文件
#include "zf_common_headfile.h"

// ============================================
// 调试配置
// ============================================
#define DEBUG_ENABLE        1
#define DEBUG_UART          UART_1
#define DEBUG_BAUDRATE      115200

#if DEBUG_ENABLE
    #define DEBUG_PRINTF(...)   printf(__VA_ARGS__)
#else
    #define DEBUG_PRINTF(...)
#endif

// ============================================
// 系统参数
// ============================================
#define SYS_CLOCK           600000000   // 系统时钟 600MHz
#define PWM_FREQ            20000       // PWM频率 20kHz
#define PWM_DUTY_MAX        1000        // PWM占空比最大值

// ============================================
// 电机编号定义
// ============================================
#define MOTOR_FL            0           // 左前轮 (Front Left)
#define MOTOR_FR            1           // 右前轮 (Front Right)
#define MOTOR_RL            2           // 左后轮 (Rear Left)
#define MOTOR_RR            3           // 右后轮 (Rear Right)
#define MOTOR_COUNT         4           // 电机总数

// ============================================
// 通用类型定义 (逐飞库已定义，此处保留兼容)
// ============================================
// int8, uint8, int16, uint16, int32, uint32 已在 zf_common_typedef.h 中定义

// ============================================
// 通用宏定义
// ============================================
#define ABS(x)              ((x) > 0 ? (x) : -(x))
#define LIMIT(x, min, max)  ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#define SIGN(x)             ((x) > 0 ? 1 : ((x) < 0 ? -1 : 0))

#endif /* __COMMON_H__ */