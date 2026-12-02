/**
 * @file    mecanum.h
 * @brief   麦轮运动学模块
 * @note    麦克纳姆轮全向移动控制
 */

#ifndef __MECANUM_H__
#define __MECANUM_H__

#include "common.h"

// ============================================
// 运动参数
// ============================================
#define SPEED_MAX           1000        // 最大速度
#define SPEED_MIN           50          // 最小启动速度
#define ACCEL_STEP          20          // 加速步长

// ============================================
// 运动方向枚举
// ============================================
typedef enum {
    MOVE_STOP = 0,          // 停止
    MOVE_FORWARD,           // 前进
    MOVE_BACKWARD,          // 后退
    MOVE_LEFT,              // 左平移
    MOVE_RIGHT,             // 右平移
    MOVE_LEFT_FORWARD,      // 左前方
    MOVE_RIGHT_FORWARD,     // 右前方
    MOVE_LEFT_BACKWARD,     // 左后方
    MOVE_RIGHT_BACKWARD,    // 右后方
    ROTATE_LEFT,            // 左旋转
    ROTATE_RIGHT,           // 右旋转
} move_direction_e;

// ============================================
// 运动控制数据结构
// ============================================
typedef struct {
    int16 vx;               // X方向速度 (前进为正)
    int16 vy;               // Y方向速度 (左为正)
    int16 wz;               // 旋转角速度 (左旋为正)
} velocity_t;

// ============================================
// PID控制结构体
// ============================================
typedef struct {
    float kp;               // 比例系数
    float ki;               // 积分系数
    float kd;               // 微分系数
    float error;            // 当前误差
    float last_error;       // 上次误差
    float integral;         // 积分累计
    float output;           // 输出值
    float integral_limit;   // 积分限幅
} pid_t;

// ============================================
// 函数声明
// ============================================

/**
 * @brief   麦轮控制初始化
 */
void mecanum_init(void);

/**
 * @brief   设置运动速度
 * @param   vx  前进速度 (-1000 ~ +1000)
 * @param   vy  横移速度 (-1000 ~ +1000)
 * @param   wz  旋转速度 (-1000 ~ +1000)
 */
void mecanum_set_velocity(int16 vx, int16 vy, int16 wz);

/**
 * @brief   按方向移动
 * @param   dir     运动方向
 * @param   speed   速度 (0 ~ 1000)
 */
void mecanum_move(move_direction_e dir, int16 speed);

/**
 * @brief   停止
 */
void mecanum_stop(void);

/**
 * @brief   速度环PID控制 (定时器中断中调用)
 * @note    建议调用周期: 10ms
 */
void mecanum_pid_control(void);

/**
 * @brief   设置PID参数
 * @param   kp  比例系数
 * @param   ki  积分系数
 * @param   kd  微分系数
 */
void mecanum_set_pid(float kp, float ki, float kd);

/**
 * @brief   获取当前轮速
 * @param   motor_id    电机编号
 * @return  当前速度
 */
int16 mecanum_get_wheel_speed(uint8 motor_id);

/**
 * @brief   获取编码器里程
 * @return  累计行走距离 (脉冲数)
 */
int32 mecanum_get_distance(void);

#endif /* __MECANUM_H__ */