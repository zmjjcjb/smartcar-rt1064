/*********************************************************************************************************************
 * 文件名称          mecanum_kinematics
 * 功能描述          麦克纳姆轮 (Mecanum Wheel) 逆运动学 — 底盘速度 → 四轮速度分配
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 *
 * 车轮布局 (俯视图, 前进方向为 +Y):
 *
 *        Front (+Y)
 *    FL(0)     FR(1)
 *       |   ^   |
 *       |   |   |
 *    RL(2)     RR(3)
 *        Rear (-Y)
 *
 *   电机索引: motor[0]=FL, motor[1]=FR, motor[2]=RL, motor[3]=RR
 *
 * 逆运动学公式 (标准 45° 辊子):
 *   V_FL = +Vx - Vy - (L+W) × ω
 *   V_FR = +Vx + Vy + (L+W) × ω
 *   V_RL = +Vx + Vy - (L+W) × ω
 *   V_RR = +Vx - Vy + (L+W) × ω
 *
 *   其中 L=半轴距 (half_wheelbase), W=半轮距 (half_track), ω 为弧度/秒
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-20        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _mecanum_kinematics_h_
#define _mecanum_kinematics_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 底盘几何参数结构体
 *============================================================================*/
typedef struct
{
    float half_wheelbase_mm;    /* 半轴距 (wheelbase / 2)                    */
    float half_track_mm;        /* 半轮距 (track_width / 2)                  */
    float wheel_radius_mm;      /* 车轮半径 (diameter / 2)                   */
    float l_plus_w;             /* 预计算: half_wheelbase + half_track       */
} mecanum_geometry_t;

/*============================================================================
 * 全局变量声明 (在 mecanum_kinematics.c 中定义)
 *============================================================================*/
extern mecanum_geometry_t mecanum_geom;

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化麦克纳姆轮运动学参数
 *
 * @param  wheelbase_mm   轴距 毫米 (前轴到后轴的距离)
 * @param  track_mm       轮距 毫米 (左轮到右轮的距离)
 * @param  wheel_dia_mm   轮径 毫米
 *
 * @note   调用时机: 在 main() 初始化阶段, encoder_distance_init 之后
 */
void mecanum_kinematics_init(float wheelbase_mm, float track_mm, float wheel_dia_mm);

/**
 * @brief  逆运动学: 底盘期望速度 → 四轮线速度
 *
 * @param  vx_mm_s          期望前进速度 mm/s (>0=前进, <0=后退)
 * @param  vy_mm_s          期望横移速度 mm/s (>0=右移, <0=左移)
 * @param  omega_deg_s      期望旋转角速度 °/s (>0=逆时针俯视)
 * @param  wheel_speeds_mm_s[4]  输出: 四轮线速度 mm/s, 索引 [FL, FR, RL, RR]
 *
 * @note   为避免车轮打滑, Vx, Vy 不应同时接近 MAX_SPEED
 */
void mecanum_inverse_kinematics(float vx_mm_s, float vy_mm_s,
                                float omega_deg_s, float wheel_speeds_mm_s[4]);

/**
 * @brief  四轮线速度 → PID 目标速度单位 (脉冲/控制周期)
 *
 * @param  wheel_speeds_mm_s[4]  四轮线速度 mm/s
 * @param  targets[4]            输出: PID 目标速度 脉冲/10ms, 索引 [FL, FR, RL, RR]
 *
 * @note   内部调用 encoder_distance_mm_s_to_target() 进行单位转换,
 *         不同轮子的 mm_per_pulse 可能不同 (不同轮径/编码器规格时)
 */
void mecanum_wheel_speeds_to_targets(const float wheel_speeds_mm_s[4],
                                     int16 targets[4]);

#endif /* _mecanum_kinematics_h_ */
