/*********************************************************************************************************************
 * 文件名称          mecanum_kinematics
 * 功能描述          麦克纳姆轮逆运动学 实现文件
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 *
 * 工作原理:
 *   给定底盘期望速度 (Vx前进, Vy横移, ω旋转), 计算每个麦克纳姆轮所需的
 *   线速度 (mm/s), 再通过 encoder_distance_mm_s_to_target() 转换为
 *   PID 控制器的目标速度单位 (脉冲/控制周期).
 *
 * 坐标系约定 (俯视图):
 *   +X = 右侧, +Y = 前方, +ω = 逆时针
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-20        Claude Code       first version
 ********************************************************************************************************************/

#include "mecanum_kinematics.h"
#include "encoder_distance.h"

/*============================================================================
 * 全局变量定义
 *============================================================================*/
mecanum_geometry_t mecanum_geom;

/*============================================================================
 * 常量
 *============================================================================*/
#define DEG_TO_RAD  (0.01745329252f)   /* PI / 180 */

/*============================================================================
 * 公共函数实现
 *============================================================================*/

/**
 * @brief  初始化麦克纳姆轮运动学参数
 *
 * 预计算半轴距、半轮距及组合项 (L+W),
 * 避免逆运动学计算中重复做除法和加法.
 */
void mecanum_kinematics_init(float wheelbase_mm, float track_mm, float wheel_dia_mm)
{
    mecanum_geom.half_wheelbase_mm = wheelbase_mm * 0.5f;
    mecanum_geom.half_track_mm     = track_mm * 0.5f;
    mecanum_geom.wheel_radius_mm   = wheel_dia_mm * 0.5f;

    /* L+W = 半轴距 + 半轮距, 逆运动学中的公共因子 */
    mecanum_geom.l_plus_w = mecanum_geom.half_wheelbase_mm + mecanum_geom.half_track_mm;
}

/**
 * @brief  逆运动学: 底盘速度 → 四轮线速度
 *
 * 标准麦克纳姆轮逆运动学 (辊子安装角 45°):
 *
 *   轮0 (FL): +Vx - Vy - (L+W) × ω
 *   轮1 (FR): +Vx + Vy + (L+W) × ω
 *   轮2 (RL): +Vx + Vy - (L+W) × ω
 *   轮3 (RR): +Vx - Vy + (L+W) × ω
 *
 * 符号说明:
 *   - Vx>0=前进时, 所有轮子同向正转 → 四行 Vx 系数全为 +
 *   - Vy>0=右移时, FL/RR 后转, FR/RL 前转 → 对角符号相反
 *   - ω>0=逆时针时, 左侧减速右侧加速 → 左侧 -ω, 右侧 +ω
 *
 * 调用频率: 主循环 (~100Hz), 非 ISR 上下文
 */
void mecanum_inverse_kinematics(float vx_mm_s, float vy_mm_s,
                                float omega_deg_s, float wheel_speeds_mm_s[4])
{
    float omega_rad_s;     /* 角速度 弧度/秒                              */
    float omega_term;      /* (L+W) × ω, 角速度贡献的线速度分量           */

    /* 度/秒 → 弧度/秒, 再乘以 (L+W) 几何因子 */
    omega_rad_s = omega_deg_s * DEG_TO_RAD;
    omega_term  = mecanum_geom.l_plus_w * omega_rad_s;

    /* 逆运动学矩阵 (45° 辊子):
       每行 = Vx贡献 + Vy贡献 ± ω贡献
       轮序: [0]=FL, [1]=FR, [2]=RL, [3]=RR */
    /* 修改后：修正后的代码 */
		wheel_speeds_mm_s[0] =  vx_mm_s + vy_mm_s - omega_term;   /* 左前 (FL) */
		wheel_speeds_mm_s[1] =  vx_mm_s - vy_mm_s + omega_term;   /* 右前 (FR) */
		wheel_speeds_mm_s[2] =  vx_mm_s - vy_mm_s - omega_term;   /* 左后 (RL) */
		wheel_speeds_mm_s[3] =  vx_mm_s + vy_mm_s + omega_term;   /* 右后 (RR) */
}

/**
 * @brief  四轮线速度 → PID 目标速度 (脉冲/控制周期)
 *
 * 调用 encoder_distance_mm_s_to_target() 进行单位转换,
 * 该函数使用各轮独立的 mm_per_pulse 系数 (支持不同轮径/编码器规格).
 *
 * 速度过小时目标可能截断为 0, 应用层应保证最小速度 ≥ 编码器分辨率.
 */
void mecanum_wheel_speeds_to_targets(const float wheel_speeds_mm_s[4],
                                     int16 targets[4])
{
    uint8 i;

    for (i = 0; i < 4; i++)
    {
        targets[i] = encoder_distance_mm_s_to_target(i, wheel_speeds_mm_s[i]);
    }
}
