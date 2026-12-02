/*********************************************************************************************************************
 * 文件名称          motion_control
 * 功能描述          底盘运动控制模块 实现文件 — 纯运动控制, 无串口依赖
 *
 * 控制算法:
 *   - 距离闭环: 外环P控制 + 梯形限速 + IMU偏航修正 (横移+旋转)
 *   - 旋转控制: 外环P控制 + 角速度限幅
 *   - 连续运动: 麦轮逆运动学直接映射
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version: 合并模块 + 去除UART
 ********************************************************************************************************************/

#include "motion_control.h"

/*============================================================================
 * 辅助宏
 *============================================================================*/
#define FABS(x)     ((x) < 0.0f ? -(x) : (x))
#define CLAMP(x, lo, hi)  (((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x))))

/*============================================================================
 * 静态变量 — 状态机
 *============================================================================*/
static motion_state_t   s_state       = MOTION_IDLE;

/*============================================================================
 * 静态变量 — 距离控制
 *============================================================================*/
static float    s_target_distance_mm   = 0.0f;
static float    s_initial_yaw_deg      = 0.0f;
static uint16   s_distance_timeout_cnt = 0;

/*============================================================================
 * 静态变量 — 旋转控制
 *============================================================================*/
static float    s_target_angle_deg  = 0.0f;
static uint16   s_turn_timeout_cnt  = 0;

/*============================================================================
 * 静态变量 — 连续运动
 *============================================================================*/
static float    s_move_vx    = 0.0f;
static float    s_move_vy    = 0.0f;
static float    s_move_omega = 0.0f;

/*============================================================================
 * 静态变量 — 可调增益
 *============================================================================*/
static float    s_dist_kp       = MOTION_DIST_KP_DEFAULT;
static float    s_yaw_kp        = MOTION_YAW_KP_DEFAULT;
static float    s_yaw_omega_kp  = MOTION_YAW_OMEGA_KP_DEFAULT;
static float    s_turn_kp       = MOTION_TURN_KP_DEFAULT;
static float    s_max_speed     = MOTION_MAX_SPEED_MM_S;

/*============================================================================
 * 静态变量 — IMU
 *============================================================================*/
static bool     s_imu_available = false;

/*============================================================================
 * 静态变量 — 运动完成标志
 *============================================================================*/
static bool     s_just_finished = false;   /**< 刚完成动作, 供调用方读取后清零 */
static float    s_finish_value  = 0.0f;    /**< 完成时的终点值 (距离或角度)     */

/*============================================================================
 * 静态函数声明
 *============================================================================*/
static void enter_state(motion_state_t new_state);
static void distance_control_update(void);
static void turn_control_update(void);
static void continuous_control_update(void);

/*============================================================================
 * 状态切换
 *============================================================================*/
static void enter_state(motion_state_t new_state)
{
    s_state = new_state;

    switch (new_state)
    {
    case MOTION_IDLE:
        pid_speed_control_set_target(0, 0, 0, 0);
        pid_enabled = false;
        break;

    case MOTION_DISTANCE:
    case MOTION_TURNING:
    case MOTION_CONTINUOUS:
    case MOTION_DIRECT:
        pid_enabled = true;
        break;

    default:
        break;
    }
}

/*============================================================================
 * 距离闭环控制
 *============================================================================*/
static void distance_control_update(void)
{
    float avg_dist  = encoder_distance_get_average_mm();
    float remaining = s_target_distance_mm - avg_dist;

    /* 超时检查 */
    if (++s_distance_timeout_cnt > (uint16)(MOTION_DISTANCE_TIMEOUT_S * 100))
    {
        s_just_finished = true;
        s_finish_value  = avg_dist;
        enter_state(MOTION_IDLE);
        return;
    }

    /* 到达判定 — 死区容差 <3mm 直接完成, 防止终点Bang-Bang振荡 */
    if (FABS(remaining) < MOTION_DISTANCE_THRESHOLD_MM)
    {
        s_just_finished = true;
        s_finish_value  = avg_dist;
        enter_state(MOTION_IDLE);
        return;
    }

    /* 距离 → 速度 (P 控制器 + 梯形限速) */
    float vx = s_dist_kp * remaining;
    float cruise = MOTION_CRUISE_SPEED_MM_S;
    if      (vx >  cruise) vx =  cruise;
    else if (vx < -cruise) vx = -cruise;

    /* 最小速度强制 + 近终点分段豁免: 最后5mm不强制最小速度, 让P控制器自然衰减 */
    if (FABS(vx) < MOTION_MIN_SPEED_MM_S)
    {
        if (FABS(remaining) > 5.0f)  /* 距目标还远 → 强制最小速度保证运动 */
        {
            vx = (vx >= 0.0f) ? MOTION_MIN_SPEED_MM_S : -MOTION_MIN_SPEED_MM_S;
        }
        /* else: 距目标≤5mm → 不强制, P控制器微小输出自然衰减至零, 消除终点抽搐 */
    }

    /* 偏航修正 — 仅用 omega 调朝向, 强制 vy=0 禁止麦轮侧滑修正偏航 */
    float vy    = 0.0f;
    float omega = 0.0f;

    if (s_imu_available)
    {
        /* 原子读取 yaw: IMU解算(5ms ISR)与电机控制(10ms)跨任务, 关中断防数据撕裂 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        float yaw = imu660ra_yaw_get_angle();
        __set_PRIMASK(primask);

        /* yaw_error = 当前朝向 − 起步初始朝向, ±180°过零规范化 */
        float yaw_error = yaw - s_initial_yaw_deg;
        // 假设单次采样最大变化不会超过360度
				if (yaw_error > 180.0f)       yaw_error -= 360.0f;
				else if (yaw_error < -180.0f) yaw_error += 360.0f;

        /* 只计算角速度补偿量 omega 来修正车头朝向.
         * vy 强制保持 0.0f — 禁止用横向速度修正偏航, 防止麦轮产生预期外侧滑 */
        omega = -s_yaw_omega_kp * yaw_error;
        omega = CLAMP(omega, -MOTION_MAX_OMEGA_DEG_S * 0.5f, MOTION_MAX_OMEGA_DEG_S * 0.5f);
    }

    /* 麦轮逆运动学 → 下发内环 PID */
    float wheel_speeds[4];
    mecanum_inverse_kinematics(vx, vy, omega, wheel_speeds);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds, targets);

    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 原地旋转控制
 *============================================================================*/
static void turn_control_update(void)
{
    /* 原子读取 yaw: IMU解算(5ms ISR)与电机控制(10ms)跨任务, 关中断防数据撕裂 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    float yaw = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
    __set_PRIMASK(primask);

    /* 绝对定位模式: remaining = target − yaw, 最短路径归一化到[-180, 180].
     * 例: yaw=72°, target=45° → raw=-27° → 最短路径=-27° → omega负 → 转回来. */
    float remaining = yaw - s_target_angle_deg;
    while (remaining >  180.0f) remaining -= 360.0f;
    while (remaining < -180.0f) remaining += 360.0f;

    /* 到达判定: 在死区内 → 保持目标, 重置超时, 不跳 IDLE.
     * 一旦被外力推离目标, P 控制器会自动输出修正力矩回到目标角度 (类似舵机锁位). */
    if (FABS(remaining) < MOTION_ANGLE_THRESHOLD_DEG)
    {
        s_turn_timeout_cnt = 0;  /* 重置超时: 保持在目标位置不触发超时 */
        /* 不 return, 继续往下算 omega → 输出微小修正 (或 0) */
    }
    else
    {
        /* 超时检查 — 仅在偏离目标时计数, 防止堵转/传感器故障 */
        if (++s_turn_timeout_cnt > (uint16)(MOTION_TURN_TIMEOUT_S * 100))
        {
            s_just_finished = true;
            s_finish_value  = yaw;
            enter_state(MOTION_IDLE);
            return;
        }
    }

    /* 角度 → 角速度 (P 控制器 + 限幅) */
    float omega = s_turn_kp * remaining;
    omega = CLAMP(omega, -MOTION_MAX_OMEGA_DEG_S, MOTION_MAX_OMEGA_DEG_S);

    /* 最小角速度强制 + 近终点分段豁免: 最后1.5°不强制最小角速度, 让P控制器自然衰减 */
    if (FABS(omega) < 10.0f)
    {
        if (FABS(remaining) > 1.5f)  /* 距目标还远 → 强制最小角速度保证旋转 */
        {
            omega = (omega >= 0.0f) ? 10.0f : -10.0f;
        }
        /* else: 距目标≤1.5° → 不强制, P控制器微小输出自然衰减, 消除终点抽搐 */
    }

    /* 麦轮纯旋转 */
    float wheel_speeds[4];
    mecanum_inverse_kinematics(0.0f, 0.0f, omega, wheel_speeds);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds, targets);

    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 连续运动控制
 *============================================================================*/
static void continuous_control_update(void)
{
    float wheel_speeds[4];
    mecanum_inverse_kinematics(s_move_vx, s_move_vy, s_move_omega, wheel_speeds);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds, targets);

    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 公共 API — 初始化
 *============================================================================*/

uint8 motion_control_init(void)
{
    uint8 warnings = 0;

    /* PID 速度闭环 (GPIO + PWM + 编码器硬件 + PIT_CH2) */
    pid_speed_control_init();
		//开启电机
		motor[0].enabled = true;
		motor[1].enabled = true;
		motor[2].enabled = true;
		motor[3].enabled = true;
	

    /* 编码器里程计 */
    encoder_distance_init_all(MOTION_WHEEL_DIAMETER_MM,
                              MOTION_ENCODER_CPR,
                              PID_PERIOD_MS);

    /* 麦轮运动学 */
    mecanum_kinematics_init(MOTION_WHEELBASE_MM,
                            MOTION_TRACK_MM,
                            MOTION_WHEEL_DIAMETER_MM);

    /* IMU660RA + 偏航校准 (~1秒) */
    if (imu660ra_driver_init() == 0)
    {
        if (imu660ra_yaw_init() == 0)
        {
            s_imu_available = true;
        }
        else
        {
            warnings |= 1;  /* bit0: IMU校准失败 */
        }
    }
    else
    {
        warnings |= 1;      /* bit0: IMU未检测到 */
    }

    /* 初始状态 */
    s_state = MOTION_IDLE;
	

    return warnings;
}

bool motion_control_imu_available(void)
{
    return s_imu_available;
}

/*============================================================================
 * 公共 API — 主循环更新
 *============================================================================*/

void motion_control_update(void)
{
    switch (s_state)
    {
    case MOTION_DISTANCE:
        distance_control_update();
        break;

    case MOTION_TURNING:
        turn_control_update();
        break;

    case MOTION_CONTINUOUS:
        continuous_control_update();
        break;

    case MOTION_DIRECT:
    case MOTION_IDLE:
    default:
        break;
    }
}

/*============================================================================
 * 公共 API — 运动指令   出现问题考虑这里IMU是否出现问题
 *============================================================================*/

uint8 motion_control_go(float dist_mm)
{
		if (FABS(dist_mm) < 0.1f)
        return 1;

    encoder_distance_reset_all();
    if (s_imu_available)
    {
        /* 软重置: 只记录当前角度作为基准, 不调用 imu_reset() 破坏滤波器收敛 */
        s_initial_yaw_deg = imu660ra_yaw_get_angle();
    }
    else
    {
        s_initial_yaw_deg = 0.0f;
				return 2;   //判断IMU是否出错
    }

    s_target_distance_mm   = dist_mm;
    s_distance_timeout_cnt = 0;
    s_just_finished        = false;
    enter_state(MOTION_DISTANCE);

    return 0;
}

uint8 motion_control_turn(float angle_deg)
{
    /* 允许 0° (回到上电朝向). 只拒绝未初始化的极端值 */
    if (angle_deg < -0.0f || angle_deg > 360.0f)
        return 1;

    if (!s_imu_available)
        return 2;

    /* 绝对定位模式: angle_deg 为目标偏航角 (0~360°, 上电朝向=0°, 正=CCW方向).
     * turn_control_update 中直接计算 remaining = target − yaw 并做最短路径修正. */
    s_target_angle_deg  = angle_deg;
    s_turn_timeout_cnt  = 0;
    s_just_finished     = false;
    enter_state(MOTION_TURNING);

    return 0;
}

void motion_control_move(float vx, float vy, float omega)
{
    if (FABS(vx) < 0.1f && FABS(vy) < 0.1f && FABS(omega) < 0.1f)
    {
        motion_control_stop();
        return;
    }

    s_move_vx    = vx;
    s_move_vy    = vy;
    s_move_omega = omega;
    enter_state(MOTION_CONTINUOUS);
}

void motion_control_stop(void)
{
    enter_state(MOTION_IDLE);
}

void motion_control_reset(void)
{
    encoder_distance_reset_all();
    if (s_imu_available) imu660ra_yaw_reset();
    enter_state(MOTION_IDLE);
}

void motion_control_direct_target(int16 s1, int16 s2, int16 s3, int16 s4)
{
    pid_speed_control_set_target(s1, s2, s3, s4);
    enter_state(MOTION_DIRECT);
}

/*============================================================================
* 公共 API — PID 参数  四个电机个性化参数已在PID_SPEED_CONTROL中存在
 *============================================================================*/

//void motion_control_set_pid_kp(float kp)
//{
//    uint32_t primask = __get_PRIMASK();
//    __disable_irq();
//    motor[0].pid.Kp = kp;
//    motor[1].pid.Kp = kp;
//    motor[2].pid.Kp = kp;
//    motor[3].pid.Kp = kp;
//    __set_PRIMASK(primask);
//}

//void motion_control_set_pid_ki(float ki)
//{
//    uint32_t primask = __get_PRIMASK();
//    __disable_irq();
//    motor[0].pid.Ki = ki;
//    motor[1].pid.Ki = ki;
//    motor[2].pid.Ki = ki;
//    motor[3].pid.Ki = ki;
//    __set_PRIMASK(primask);
//}

//void motion_control_set_pid_kd(float kd)
//{
//    uint32_t primask = __get_PRIMASK();
//    __disable_irq();
//    motor[0].pid.Kd = kd;
//    motor[1].pid.Kd = kd;
//    motor[2].pid.Kd = kd;
//    motor[3].pid.Kd = kd;
//    __set_PRIMASK(primask);
//}

//void motion_control_set_pid_kf(float kf)
//{
//    uint32_t primask = __get_PRIMASK();
//    __disable_irq();
//    motor[0].pid.Kf = kf;
//    motor[1].pid.Kf = kf;
//    motor[2].pid.Kf = kf;
//    motor[3].pid.Kf = kf;
//    __set_PRIMASK(primask);
//}

/*============================================================================
 * 公共 API — 外环增益
 *============================================================================*/

void motion_control_set_dist_kp(float kp)  { s_dist_kp = kp; }
void motion_control_set_yaw_kp(float kp)   { s_yaw_kp = kp; }
void motion_control_set_turn_kp(float kp)  { s_turn_kp = kp; }

void motion_control_set_max_speed(float mm_s)
{
    if (mm_s < 10.0f)   mm_s = 10.0f;
    if (mm_s > 2000.0f) mm_s = 50.0f;  //初期速度先小一点
    s_max_speed = mm_s;
}

/*============================================================================
 * 公共 API — 状态查询
 *============================================================================*/

motion_state_t motion_control_get_state(void)
{
    return s_state;
}

bool motion_control_is_done(void)
{
    if (s_just_finished)
    {
        s_just_finished = false;  /* 一次性读取, 读完清零 */
        return true;
    }
    return false;
}

float motion_control_get_remaining(void)
{
    switch (s_state)
    {
    case MOTION_DISTANCE:
        return s_target_distance_mm - encoder_distance_get_average_mm();

    case MOTION_TURNING:
        if (s_imu_available)
        {
            /* 绝对定位模式: remaining = target − yaw, 最短路径修正 */
            float yaw = imu660ra_yaw_get_angle();
            float remaining = yaw - s_target_angle_deg;
            while (remaining >  180.0f) remaining -= 360.0f;
            while (remaining < -180.0f) remaining += 360.0f;
            return remaining;
        }
        return 0.0f;

    case MOTION_CONTINUOUS:
        return 0.0f;  /* 连续运动无"剩余"概念 */

    default:
        return 0.0f;
    }
}

float motion_control_get_yaw(void)
{
    if (s_imu_available)
        return imu660ra_yaw_get_angle();
    return 0.0f;
}

/*============================================================================
 * 公共 API — 遥测数据
 *============================================================================*/

void motion_control_get_telemetry(motion_telem_t *t)
{
    if (!t) return;

    t->state  = s_state;
    t->imu_ok = s_imu_available;
    t->yaw_deg = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;

    /* 临界区保护 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    t->speed[0] = motor[0].current_speed;
    t->speed[1] = motor[1].current_speed;
    t->speed[2] = motor[2].current_speed;
    t->speed[3] = motor[3].current_speed;
    __set_PRIMASK(primask);

    /* 剩余距离/角度 */
    switch (s_state)
    {
    case MOTION_DISTANCE:
        t->remaining = s_target_distance_mm - encoder_distance_get_average_mm();
        break;

    case MOTION_TURNING:
        if (s_imu_available)
        {
            /* 绝对定位模式: remaining = target − yaw, 最短路径修正 */
            float yaw = imu660ra_yaw_get_angle();
            float remaining = yaw - s_target_angle_deg;
            while (remaining >  180.0f) remaining -= 360.0f;
            while (remaining < -180.0f) remaining += 360.0f;
            t->remaining = remaining;
        }
        else
        {
            t->remaining = 0.0f;
        }
        break;

    case MOTION_CONTINUOUS:
        t->remaining = s_move_vx;
        break;

    default:
        t->remaining = 0.0f;
        break;
    }
}
