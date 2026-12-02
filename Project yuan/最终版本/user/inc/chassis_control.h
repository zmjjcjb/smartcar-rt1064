/*********************************************************************************************************************
 * 文件名称          chassis_control
 * 功能描述          底盘综合运动控制模块 — 距离闭环 + 麦轮运动学 + IMU偏航修正 + PID自动调参
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式) × 4
 * 适配传感器        IMU660RA + 正交编码器 × 4
 *
 * === 控制架构 ===
 *
 *   外环 (chassis_control_update, ~100Hz)
 *     ├─ 状态机: IDLE / DISTANCE / TURNING / CONTINUOUS / TUNING / DIRECT
 *     ├─ 距离PID → Vx, 偏航PID → Vy + ω
 *     └─ 麦轮逆运动学 → 4轮目标速度 → 下发给内环PID
 *
 *   内环 (PIT_CH2 ISR, 100Hz, pid_speed_control 模块)
 *     └─ 编码器反馈 → PID速度闭环 → DRV8701E PH/EN 输出
 *
 * === 使用示例 ===
 *
 *   // main.c 中:
 *   chassis_control_init();
 *   interrupt_global_enable(0);
 *   motor[0].enabled = motor[1].enabled = motor[2].enabled = motor[3].enabled = true;
 *
 *   while(1) {
 *       command_handler_poll();      // 串口指令 → 调用 chassis_control_xxx()
 *       chassis_control_update();    // 状态机 + 遥测
 *       system_delay_ms(10);
 *   }
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version: 从 main_new.c 模块化拆分
 ********************************************************************************************************************/

#ifndef _chassis_control_h_
#define _chassis_control_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 机械参数 (根据实际小车修改!)
 *============================================================================*/

/** @brief 车轮直径 mm */
#define CHASSIS_WHEEL_DIAMETER_MM       (65.0f)

/** @brief 编码器线数 (正交编码器, CPR = 线数 × 4) */
#define CHASSIS_ENCODER_LINES           (500)
#define CHASSIS_ENCODER_CPR             (CHASSIS_ENCODER_LINES * 4)

/** @brief 轴距 mm (前轴→后轴) */
#define CHASSIS_WHEELBASE_MM            (200.0f)

/** @brief 轮距 mm (左轮→右轮) */
#define CHASSIS_TRACK_MM                (180.0f)

/*============================================================================
 * 速度限制
 *============================================================================*/

/** @brief 最大线速度 mm/s */
#define CHASSIS_MAX_SPEED_MM_S          (500.0f)

/** @brief 巡航速度 mm/s (距离控制时的目标上限) */
#define CHASSIS_CRUISE_SPEED_MM_S       (300.0f)

/** @brief 最大旋转角速度 °/s */
#define CHASSIS_MAX_OMEGA_DEG_S         (180.0f)

/** @brief 最小运动速度 mm/s (低于此值强制停止) */
#define CHASSIS_MIN_SPEED_MM_S          (10.0f)

/*============================================================================
 * 外环控制增益默认值 (可串口在线修改)
 *============================================================================*/

/** @brief 距离环 P 增益: Vx(mm/s) = Kp × 剩余距离(mm) */
#define CHASSIS_DIST_KP_DEFAULT         (2.0f)

/** @brief 偏航横移修正 P 增益: Vy(mm/s) = Kp × 偏航误差(°) */
#define CHASSIS_YAW_KP_DEFAULT          (30.0f)

/** @brief 偏航旋转修正 P 增益: ω(°/s) = Kp × 偏航误差(°) */
#define CHASSIS_YAW_OMEGA_KP_DEFAULT    (15.0f)

/** @brief 旋转环 P 增益: ω(°/s) = Kp × 剩余角度(°) */
#define CHASSIS_TURN_KP_DEFAULT         (4.0f)

/*============================================================================
 * 阈值与超时
 *============================================================================*/

/** @brief 距离到达阈值 mm */
#define CHASSIS_DISTANCE_THRESHOLD_MM   (5.0f)

/** @brief 角度到达阈值 ° */
#define CHASSIS_ANGLE_THRESHOLD_DEG     (2.0f)

/** @brief 距离控制超时秒 (防止堵转) */
#define CHASSIS_DISTANCE_TIMEOUT_S      (30)

/** @brief 旋转控制超时秒 */
#define CHASSIS_TURN_TIMEOUT_S          (15)

/** @brief 遥测间隔: N × 10ms */
#define CHASSIS_TELEM_TICK_MAX          (5)

/*============================================================================
 * 状态机枚举
 *============================================================================*/
typedef enum
{
    CHASSIS_STATE_IDLE          = 0,    /**< 待机: 电机制动, 等待指令              */
    CHASSIS_STATE_DISTANCE      = 1,    /**< 距离闭环: go 指令执行中              */
    CHASSIS_STATE_TURNING       = 2,    /**< 原地旋转: turn 指令执行中            */
    CHASSIS_STATE_CONTINUOUS    = 3,    /**< 连续运动: move 指令执行中            */
    CHASSIS_STATE_TUNING        = 4,    /**< 自动调参: tune 指令执行中            */
    CHASSIS_STATE_DIRECT        = 5,    /**< 直驱模式: target 指令手动控制         */
} chassis_state_t;

/*============================================================================
 * 公共 API — 初始化
 *============================================================================*/

/**
 * @brief  初始化底盘控制模块 (含所有子模块)
 * @return uint8  0=成功, 非0=有警告 (如IMU缺失)
 * @note   初始化顺序:
 *          1. PID速度闭环 (GPIO+PWM+编码器+PIT_CH2)
 *          2. 编码器里程计
 *          3. 麦轮运动学参数
 *          4. IMU660RA 驱动 + 偏航角校准 (~1秒)
 *          5. PID自动调参模块
 *         调用前需: clock_init(), uart_protocol_init(), system_delay_ms(300)
 */
uint8   chassis_control_init(void);

/** @brief 查询IMU是否可用 */
bool    chassis_control_imu_available(void);

/*============================================================================
 * 公共 API — 主循环更新
 *============================================================================*/

/**
 * @brief  底盘状态机更新 (主循环中调用, ~100Hz)
 * @note   每 CHASSIS_TELEM_TICK_MAX 次调用自动发送遥测
 *         包含: 距离控制 / 旋转控制 / 连续运动 / 调参轮询
 */
void    chassis_control_update(void);

/*============================================================================
 * 公共 API — 运动指令
 *============================================================================*/

/** @brief 直线行驶目标距离
 *  @param dist_mm  距离 mm (正=前进, 负=后退) */
void    chassis_control_go(float dist_mm);

/** @brief 原地旋转目标角度 (需IMU)
 *  @param angle_deg  角度 ° (正=CCW逆时针, 负=CW顺时针) */
void    chassis_control_turn(float angle_deg);

/** @brief 连续麦轮运动 (robot-centric)
 *  @param vx     前进速度 mm/s
 *  @param vy     横移速度 mm/s (>0=右移)
 *  @param omega  旋转角速度 °/s (>0=CCW) */
void    chassis_control_move(float vx, float vy, float omega);

/** @brief 紧急停止 + 回待机态 */
void    chassis_control_stop(void);

/** @brief 清零编码器里程 + 偏航角归零 */
void    chassis_control_reset(void);

/** @brief 手动直驱4路目标速度 (绕过外环)
 *  @param s1~s4  目标速度 脉冲/PID周期 */
void    chassis_control_direct_target(int16 s1, int16 s2, int16 s3, int16 s4);

/*============================================================================
 * 公共 API — PID 参数 (4路统一)
 *============================================================================*/

void    chassis_control_set_pid_kp(float kp);
void    chassis_control_set_pid_ki(float ki);
void    chassis_control_set_pid_kd(float kd);
void    chassis_control_set_pid_kf(float kf);

/*============================================================================
 * 公共 API — 外环增益
 *============================================================================*/

void    chassis_control_set_dist_kp(float kp);
void    chassis_control_set_yaw_kp(float kp);
void    chassis_control_set_turn_kp(float kp);
void    chassis_control_set_max_speed(float mm_s);

/*============================================================================
 * 公共 API — 自动调参
 *============================================================================*/

/** @brief 启动单电机自动调参 (车轮必须悬空!)
 *  @param motor_index  电机编号 1~4 */
void    chassis_control_start_autotune(uint8 motor_index);

/** @brief 停止当前调参 */
void    chassis_control_stop_autotune(void);

/*============================================================================
 * 公共 API — 状态查询
 *============================================================================*/

/** @brief 获取当前状态机状态 */
chassis_state_t chassis_control_get_state(void);

/** @brief 通过串口打印全部可调参数 */
void    chassis_control_print_status(void);

/** @brief 发送一帧遥测数据 (VOFA+ 兼容格式) */
void    chassis_control_send_telemetry(void);

#endif /* _chassis_control_h_ */
