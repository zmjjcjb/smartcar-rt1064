/*********************************************************************************************************************
 * 文件名称          encoder_distance
 * 功能描述          基于正交编码器的 4路独立 距离累计计算 (Odometry)
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配编码器        正交编码器 (quadrature encoder) × 4
 *
 * 使用说明:
 *   1. 在 main.c 初始化阶段调用 encoder_distance_init_all() 或 _init()
 *   2. 在 isr.c 的 PIT_IRQHandler 中, pid_speed_control_update() 之后
 *      添加: encoder_distance_update();
 *   3. 在主循环中调用 encoder_distance_get_mm() 读取实时距离
 *
 * ISR 集成示例 (isr.c):
 *   void PIT_IRQHandler(void)
 *   {
 *       if(pit_flag_get(PIT_CH0))
 *       {
 *           pit_flag_clear(PIT_CH0);
 *           pid_speed_control_update();
 *           encoder_distance_update();      // <-- 添加这行
 *       }
 *   }
 *
 * 距离换算公式:
 *   mm_per_pulse = (π × wheel_diameter_mm) / pulses_per_rev
 *   distance_mm  = total_pulses × mm_per_pulse
 *   例: 65mm 轮径, 500线编码器 → CPR=2000 → mm_per_pulse = π×65/2000 = 0.102mm
 *
 * 编码器 CPR (Counts Per Revolution) 说明:
 *   正交编码器每线产生 4 个计数 (A相上升沿/下降沿 + B相上升沿/下降沿)
 *   例: 500 线编码器 → CPR = 500 × 4 = 2000
 *   请务必传入 ×4 后的 CPR 值, 否则距离会差 4 倍!
 *
 * 方向约定:
 *   电机正转时编码器正向计数 → distance_mm 为正
 *   电机反转时编码器反向计数 → distance_mm 为负
 *
 * 速度量化噪声:
 *   基于单周期差分计算, 最小分辨率 = (1脉冲/周期) × mm_per_pulse × (1000/周期ms)
 *   例: 500线编码器, 65mm轮径, 10ms周期 → 分辨率约 10.2mm/s
 *   低速时速度读数会抖, 建议应用层做滑动平均或低通滤波。
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-03        Claude Code       first version
 * 2026-06-03        Claude Code       v1.1: 添加方向反转、平均距离、单位转换
 * 2026-06-03        Claude Code       v1.3: 添加 is_active 字段 (防未初始化外设访问)
 ********************************************************************************************************************/

#ifndef _encoder_distance_h_
#define _encoder_distance_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 编码器距离追踪结构体
 *
 * 每路编码器维护一份实例, 包含:
 *   - 累计脉冲/距离 (ISR 写, 主循环读)
 *   - 差分计算的上一周期快照
 *   - 预计算的换算系数 (加速转换, 避免每次浮点除法)
 *   - 方向反转标志 (适配麦轮反向安装)
 *============================================================================*/
typedef struct
{
    int32  total_pulses;               /* 累计脉冲数 (有符号, 正=正向旋转)            */
    float  distance_mm;                /* 累计距离 毫米                               */
    int16  prev_raw_count;             /* 上一周期编码器原始值 (用于差分计算)         */
    int16  speed_pulses;               /* 本周期脉冲增量 (用于瞬时速度换算)           */
    float  mm_per_pulse;               /* 毫米/脉冲 (预计算: wheel_circumference / CPR) */
    uint16 pulses_per_rev;             /* 编码器每转脉冲数 CPR = 线数 × 4             */
    float  wheel_circumference_mm;     /* 轮子周长 毫米 (π × 直径)                    */
    uint16 update_period_ms;           /* 更新周期 毫秒 (需与 PIT 周期一致)           */
    bool   direction_invert;           /* 方向反转标志: true=取反编码器方向            */
    bool   first_update;               /* 首次更新标志 (避免初始化跳变)               */
    bool   is_active;                  /* 激活标志: true=本路已初始化, ISR中安全读取   */
} encoder_distance_t;

/*============================================================================
 * 全局变量声明 (在 encoder_distance.c 中定义)
 *============================================================================*/
extern volatile encoder_distance_t encoder_dist[4];  /* 4路编码器距离, ISR 共享 */

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化单路编码器距离计算
 *
 * @param  motor_index       电机/编码器索引 (0~3, 对应电机1~4)
 * @param  wheel_diameter_mm 轮子直径 毫米
 *                           实际测量方法: 让车轮转一圈, 测量行驶距离 ÷ π
 * @param  pulses_per_rev    编码器每转脉冲数 (CPR = 编码器线数 × 4)
 *                           例: 500线正交编码器 → 传入 2000
 * @param  update_period_ms  更新周期 毫秒 (必须与 PIT 定时器周期一致)
 *                           例: PIT_CH0=10ms → 传入 10
 *
 * @note   如果 4 个轮子参数相同, 直接用 encoder_distance_init_all() 更方便
 */
void encoder_distance_init(uint8 motor_index, float wheel_diameter_mm,
                           uint16 pulses_per_rev, uint16 update_period_ms);

/**
 * @brief  初始化全部 4 路编码器 (统一参数)
 *
 * @param  wheel_diameter_mm 轮子直径 毫米 (4个轮子相同)
 * @param  pulses_per_rev    编码器 CPR (线数 × 4)
 * @param  update_period_ms  PIT 更新周期 毫秒
 *
 * @note   若各轮子参数不同 (如前后轮直径不同), 请分别调用 _init()
 */
void encoder_distance_init_all(float wheel_diameter_mm,
                               uint16 pulses_per_rev, uint16 update_period_ms);

/**
 * @brief  设置单路编码器的方向反转
 *
 * @param  motor_index  电机索引 (0~3)
 * @param  invert       true = 反转方向 (距离取反), false = 正常
 *
 * @note   用于麦轮底盘: 如果某个电机物理上反向安装 (电机正转对应车轮后转),
 *         设置 direction_invert=true, 使该路距离的符号与其他路一致。
 *         调用时机: init 之后, 开始运动之前。
 */
void encoder_distance_set_direction_invert(uint8 motor_index, bool invert);

/**
 * @brief  更新 4 路距离累计 (在 PIT ISR 中调用)
 *
 * @note   此函数必须在 ISR 上下文中调用, 执行以下操作:
 *           1. 读取 4 路编码器原始计数 (不清零)
 *           2. 差分计算本周期脉冲增量 (int16 自然回绕处理溢出)
 *           3. 若 direction_invert=true, 取反脉冲增量
 *           4. 累计 total_pulses + 换算 distance_mm
 *         首次调用仅记录 prev_raw_count, 不累计距离,
 *         避免编码器非零初始值导致的虚假跳变。
 *
 * @warning 必须与 encoder_distance_init 中设置的 update_period_ms 频率一致
 * @warning 若与 pid_speed_control_update 在同一 ISR 中, 建议在其之后调用
 */
void encoder_distance_update(void);

/**
 * @brief  获取累计距离
 *
 * @param  motor_index  电机索引 (0~3)
 * @return float        累计距离 毫米
 *                      正数 = 正向 (编码器正转) 行驶距离
 *                      负数 = 反向 (编码器反转) 行驶距离
 *
 * @note   可在 ISR 外部安全调用 (单精度 float 在 M7 上原子读取)
 */
float encoder_distance_get_mm(uint8 motor_index);

/**
 * @brief  获取 4 路平均距离
 *
 * @return float  4 路距离的平均值 毫米
 *
 * @note   等价于 (dist[0]+dist[1]+dist[2]+dist[3])/4
 *         对于平整路面直线行驶, 4 路距离基本相等;
 *         对于打滑或转弯, 各路不等, 平均值近似车辆中心位移。
 */
float encoder_distance_get_average_mm(void);

/**
 * @brief  获取累计脉冲数
 *
 * @param  motor_index  电机索引 (0~3)
 * @return int32        累计脉冲数 (有符号)
 *
 * @note   用于标定/调试, 等效于 encoder_dist[motor_index].total_pulses
 */
int32 encoder_distance_get_pulses(uint8 motor_index);

/**
 * @brief  获取瞬时速度 (毫米/秒)
 *
 * @param  motor_index  电机索引 (0~3)
 * @return float        当前速度 毫米/秒
 *                      正数 = 正向, 负数 = 反向
 *
 * @note   速度 = 本周期脉冲增量 × mm_per_pulse × (1000 / update_period_ms)
 *         可在 ISR 外部安全调用
 */
float encoder_distance_get_speed_mm_s(uint8 motor_index);

/**
 * @brief  获取瞬时速度 (脉冲/PID控制周期)
 *
 * @param  motor_index  电机索引 (0~3)
 * @return int16        本周期脉冲增量 (有符号)
 *
 * @note   返回 PID 控制器的原始速度单位 (脉冲/周期),
 *         可直接与 motor[i].current_speed 或 motor[i].target_speed 比较,
 *         无需浮点转换。用于调试和 PID 调参。
 */
int16 encoder_distance_get_speed_pulses(uint8 motor_index);

/**
 * @brief  将 mm/s 转换为 PID 目标速度单位 (脉冲/控制周期)
 *
 * @param  motor_index  电机索引 (0~3)
 * @param  speed_mm_s   目标速度 毫米/秒
 * @return int16        PID 目标速度 脉冲/控制周期
 *
 * @note   转换公式: target = speed_mm_s / mm_per_pulse × (update_period_ms / 1000)
 *         例: 65mm轮径 2000CPR 10ms周期, 500mm/s → 49 脉冲/周期
 *         整数截断, 低速可能返回 0 (需要 ≥ 最小可检测速度)
 */
int16 encoder_distance_mm_s_to_target(uint8 motor_index, float speed_mm_s);

/**
 * @brief  清零单路距离
 *
 * @param  motor_index  电机索引 (0~3)
 *
 * @note   清零 total_pulses、distance_mm 和 speed_pulses
 *         使用临界区保护 (关中断), 防止 ISR 并发写入造成数据不一致
 *         同时在临界区内读取当前编码器值写入 prev_raw_count,
 *         确保复位后第一个 ISR delta 仅包含复位之后的运动
 */
void encoder_distance_reset(uint8 motor_index);

/**
 * @brief  清零全部 4 路距离
 *
 * @note   典型用法: 每次出发前清零, 行驶中读取实时距离
 *         使用临界区保护 (关中断), 同步 prev_raw_count
 */
void encoder_distance_reset_all(void);

#endif /* _encoder_distance_h_ */
