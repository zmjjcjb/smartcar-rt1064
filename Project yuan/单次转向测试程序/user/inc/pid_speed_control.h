/*********************************************************************************************************************
 * 文件名称          pid_speed_control
 * 功能描述          基于编码器反馈的 4路独立 PID 速度闭环控制
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式)
 * 适配编码器        正交编码器 (quadrature encoder)
 *
 * 使用说明:
 *   1. 将 pid_speed_control.c 添加到工程 user/src/
 *   2. 将 pid_speed_control.h 添加到工程 user/inc/
 *   3. 在 isr.c 中修改两个地方 (详见下方 "ISR 修改说明")
 *   4. 在 main.c 中调用 pid_speed_control_init() 初始化
 *
 * ISR 修改说明 (已完成!):
 *   PIT_IRQHandler 中, PIT_CH2 分支已添加调用:
 *       if(pit_flag_get(PIT_CH2))
 *       {
 *           pid_speed_control_update();   // PID计算+PWM输出
 *           encoder_distance_update();     // 编码器距离累计
 *           pit_flag_clear(PIT_CH2);
 *       }
 *
 * 速度单位换算:
 *   目标速度单位 = 编码脉冲数 / 控制周期 (默认10ms)
 *   RPM = (目标速度 * 60000) / (编码器线数 * 控制周期ms)
 *   例: 500线编码器, 10ms周期, 目标100 → RPM = 100*60000/(500*10) = 1200 RPM
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-01        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _pid_speed_control_h_
#define _pid_speed_control_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 电机引脚定义 (来自 E3_04 四电机例程)
 *
 * 接线说明:
 *   电机1: DIR→C9,  PWM→C8  (PWM2 模块1 通道A)
 *   电机2: DIR→C7,  PWM→C6  (PWM2 模块0 通道A)
 *   电机3: DIR→D2,  PWM→D3  (PWM2 模块3 通道B)
 *   电机4: DIR→C10, PWM→C11 (PWM2 模块2 通道B)
 *============================================================================*/
#define MOTOR1_DIR              (C9)                        // 电机1 方向引脚 (PH)
#define MOTOR1_PWM              (PWM2_MODULE1_CHA_C8)       // 电机1 速度引脚 (EN)

#define MOTOR2_DIR              (C7)                        // 电机2 方向引脚 (PH)
#define MOTOR2_PWM              (PWM2_MODULE0_CHA_C6)       // 电机2 速度引脚 (EN)

#define MOTOR3_DIR              (D2)                        // 电机3 方向引脚 (PH)
#define MOTOR3_PWM              (PWM2_MODULE3_CHB_D3)       // 电机3 速度引脚 (EN)

#define MOTOR4_DIR              (C10)                       // 电机4 方向引脚 (PH)
#define MOTOR4_PWM              (PWM2_MODULE2_CHB_C11)      // 电机4 速度引脚 (EN)

/*============================================================================
 * 编码器引脚定义 (来自 E2_01 正交编码器例程)
 *
 * QTIMER1 管理 ENC1 + ENC2,  QTIMER2 管理 ENC3 + ENC4
 * 每路占用 2 个 MCU 引脚: A相 (计数) + B相 (方向判别)
 *============================================================================*/
#define ENCODER_1               (QTIMER1_ENCODER1)          // 编码器1 (电机1)
#define ENCODER_1_A             (QTIMER1_ENCODER1_CH1_C0)   // A相 → MCU C0
#define ENCODER_1_B             (QTIMER1_ENCODER1_CH2_C1)   // B相 → MCU C1

#define ENCODER_2               (QTIMER1_ENCODER2)          // 编码器2 (电机2)
#define ENCODER_2_A             (QTIMER1_ENCODER2_CH1_C2)   // A相 → MCU C2
#define ENCODER_2_B             (QTIMER1_ENCODER2_CH2_C24)  // B相 → MCU C24

#define ENCODER_3               (QTIMER2_ENCODER1)          // 编码器3 (电机3)
#define ENCODER_3_A             (QTIMER2_ENCODER1_CH1_C3)   // A相 → MCU C3
#define ENCODER_3_B             (QTIMER2_ENCODER1_CH2_C4)   // B相 → MCU C4

#define ENCODER_4               (QTIMER2_ENCODER2)          // 编码器4 (电机4)
#define ENCODER_4_A             (QTIMER2_ENCODER2_CH1_C5)   // A相 → MCU C5
#define ENCODER_4_B             (QTIMER2_ENCODER2_CH2_C25)  // B相 → MCU C25

/*============================================================================
 * 系统参数宏定义
 *============================================================================*/
#define PWM_FREQ                (17000)                     // PWM 载波频率 Hz (17kHz, 高于人耳听觉范围)
#define PID_PERIOD_MS           (10)                        // PID 控制周期 ms (100Hz 控制频率)
#define MAX_DUTY_PERCENT        (80)                        // 最大占空比 % (安全限制, 防止电机失控)
#define MIN_DUTY_PERCENT        (20)                        // 最小占空比 % (克服静摩擦, |duty|>0时强制≥此值)
#define PIT_CH                  (PIT_CH2)                   // 使用的 PIT 定时器通道 (CH0=IMU, CH1=ICM42688, CH2=PID+编码器)
#define INTEGRAL_SEPARATION_THRESHOLD  (50)                   // 积分分离阈值: |error|超过此值时暂停积分累加 (脉冲/周期)
                                                             //   最大速度 ~49脉冲/周期 (500mm/s, 2000CPR), 阈值50 → 大瞬态冻结, 正常跟踪活跃
#define TARGET_DECEL_STEP              (4)                    // 降速斜率限幅: 每个控制周期(10ms)目标速度最多"向0减小"的幅度 (脉冲/周期)
                                                             //   仅限制"降速/反向", "升速"即时跟随 → 不影响原有优秀的升速表现。
                                                             //   作用: 把突然的降速指令整形成匀减速斜坡, 让积分器有时间自然收敛到
                                                             //         新稳态, 从根本上消除位置式PID降速时的欠调(超调)。
                                                             //   调参: 调大→降速更快(越接近原来的突变, 超调风险回升);
                                                             //         调小→降速更柔和。 4 → 从100降到0约需 100/4*10ms = 250ms。

/*============================================================================
 * PID 控制器结构体
 * 每个电机维护独立的 PID 状态 (积分、上次误差), 但 Kp/Ki/Kd 全局共享
 *============================================================================*/
typedef struct
{
    float Kp;                       // 比例增益 (Proportional)
    float Ki;                       // 积分增益 (Integral)
    float Kd;                       // 微分增益 (Derivative)
    float Kf;                       // 前馈增益 (Feedforward)
    float integral;                 // 积分累加器 (带抗饱和钳位)
    float prev_speed;               // 上一次实测速度 (用于微分先行计算)
    float output;                   // PID 输出值 (-MAX_DUTY_PERCENT ~ +MAX_DUTY_PERCENT)
    float integral_limit;           // 积分抗饱和上限 (绝对值)
} pid_controller_t;

/*============================================================================
 * 电机控制状态结构体
 *============================================================================*/
typedef struct
{
    int16  target_speed;            // 目标速度 (编码脉冲/PID控制周期) — 上位机/外环下发的原始指令值
    int16  active_target;           // 参考整形后的实际跟踪目标 (仅内部使用): 升速即时=target_speed,
                                    //   降速则按 TARGET_DECEL_STEP 斜率逼近, PID 实际跟踪的是它而非 target_speed
    int16  current_speed;           // 当前实测速度 (编码脉冲/PID控制周期)
    int16  prev_encoder_count;      // 上一周期编码器原始读数 (用于差分计算, 避免清零)
    int16  duty_output;             // 当前输出的占空比 (-100 ~ +100, 负数=反转)
    pid_controller_t pid;           // PID 控制器实例
    bool   enabled;                 // 该电机是否使能
    bool   direction_invert;        // 编码器方向反转: true=取反编码器读数 (适配反向接线)
} motor_state_t;

/*============================================================================
 * 全局变量声明 (在 pid_speed_control.c 中定义)
 *============================================================================*/
extern volatile motor_state_t motor[4];      // 4个电机的状态数组 (索引 0~3 对应电机1~4) — ISR 共享
extern volatile bool pid_enabled;            // 全局 PID 使能标志 — ISR 共享

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化 PID 速度控制系统
 * @note   初始化所有硬件: GPIO方向引脚、PWM速度引脚、正交编码器、
 *         PIT定时器。调用后电机处于 STOP 状态。
 * @warning 必须在 clock_init() 和 system_delay_ms(300) 之后调用
 */
void pid_speed_control_init(void);

/**
 * @brief  PID 速度控制更新函数 (在 PIT 中断服务函数中调用)
 * @note   此函数执行完整的控制循环:
 *           1. 读取 4 路编码器脉冲数 → 当前速度
 *           2. 对每路电机运行 PID 计算 → 输出占空比
 *           3. 设置 GPIO 方向 + PWM 占空比
 *         若 pid_enabled == false, 则跳过 PID 计算, 电机制动。
 * @warning 必须在 ISR (中断服务函数) 上下文中调用, 执行时间需 < PIT 周期
 */
void pid_speed_control_update(void);

/**
 * @brief  设置 4 路电机目标速度
 * @param  speed1  电机1 目标速度 (编码脉冲/控制周期, 有符号)
 * @param  speed2  电机2 目标速度
 * @param  speed3  电机3 目标速度
 * @param  speed4  电机4 目标速度
 * @note   正数=前进, 负数=后退, 零=停止
 */
void pid_speed_control_set_target(int16 speed1, int16 speed2,
                                   int16 speed3, int16 speed4);

/**
 * @brief  设置 PID 四个增益参数 (4路电机统一设置)
 * @param  Kp  比例增益 (P) — 响应当前误差
 * @param  Ki  积分增益 (I) — 消除稳态误差
 * @param  Kd  微分增益 (D) — 抑制超调/震荡
 * @param  Kf  前馈增益 (F) — 目标速度→占空比直接映射 (Kf=1.0 时 output ≈ target_speed)
 * @note   建议首次调试: Kp=0.5, Ki=0.05, Kd=0.0, Kf=1.0 (前馈主导, PID 微调)
 *         无扰切换 (Bumpless Transfer): 修改 Ki 时按比例重算积分值
 */
void pid_speed_control_set_pid_params(float Kp, float Ki, float Kd, float Kf);

void pid_speed_control_set_single_pid_params(uint8 motor_index, float Kp, float Ki, float Kd, float Kf);

/**
 * @brief  设置单路编码器方向反转 (同步 encoder_distance 模块)
 * @param  motor_index  电机索引 (0~3)
 * @param  invert       true=反转编码器读数方向
 * @note   用于适配编码器接线与电机实际转向不一致的情况。
 *         会自动同步 encoder_distance_set_direction_invert()。
 */
void pid_speed_control_set_direction_invert(uint8 motor_index, bool invert);

/**
 * @brief  紧急制动单路电机 (立即切断 PWM 并清零状态)
 * @param  motor_index  电机索引 (0~3)
 * @note   用于自动调参检测到编码器反转后立即制动, 避免检测阶段的高占空比
 *         在 PID 接管前产生过冲。清零积分、目标速度、prev_speed。
 *         可在 ISR 上下文中调用 (不包含 printf/delay)。
 */
void pid_speed_control_brake_motor(uint8 motor_index);

#endif /* _pid_speed_control_h_ */
