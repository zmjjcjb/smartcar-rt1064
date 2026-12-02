/*********************************************************************************************************************
 * 文件名称          chassis_control
 * 功能描述          底盘综合运动控制模块 实现文件
 *
 * 控制算法:
 *   - 距离闭环: 外环P控制 + 梯形限速 + IMU偏航修正
 *   - 旋转控制: 外环P控制 + 角速度限幅
 *   - 连续运动: 直接麦轮逆运动学映射
 *   - 遥测: VOFA+ FireWater 兼容格式, 50ms间隔
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version
 ********************************************************************************************************************/

#include "chassis_control.h"

/*============================================================================
 * 辅助宏
 *============================================================================*/
#define ABS(x)      ((x) < 0 ? -(x) : (x))
#define FABS(x)     ((x) < 0.0f ? -(x) : (x))
#define CLAMP(x, lo, hi)  (((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x))))

/*============================================================================
 * 静态全局变量 — 状态机
 *============================================================================*/
static chassis_state_t  s_state           = CHASSIS_STATE_IDLE;
static chassis_state_t  s_prev_state      = CHASSIS_STATE_IDLE;

/*============================================================================
 * 静态全局变量 — 距离控制
 *============================================================================*/
static float    s_target_distance_mm   = 0.0f;
static float    s_initial_yaw_deg      = 0.0f;
static uint16   s_distance_timeout_cnt = 0;

/*============================================================================
 * 静态全局变量 — 旋转控制
 *============================================================================*/
static float    s_target_angle_deg  = 0.0f;
static uint16   s_turn_timeout_cnt  = 0;

/*============================================================================
 * 静态全局变量 — 连续运动
 *============================================================================*/
static float    s_move_vx    = 0.0f;
static float    s_move_vy    = 0.0f;
static float    s_move_omega = 0.0f;

/*============================================================================
 * 静态全局变量 — 可调增益
 *============================================================================*/
static float    s_dist_kp       = CHASSIS_DIST_KP_DEFAULT;
static float    s_yaw_kp        = CHASSIS_YAW_KP_DEFAULT;
static float    s_yaw_omega_kp  = CHASSIS_YAW_OMEGA_KP_DEFAULT;
static float    s_turn_kp       = CHASSIS_TURN_KP_DEFAULT;
static float    s_max_speed     = CHASSIS_MAX_SPEED_MM_S;

/*============================================================================
 * 静态全局变量 — 遥测
 *============================================================================*/
static uint8    s_telem_tick = 0;

/*============================================================================
 * 静态全局变量 — IMU
 *============================================================================*/
static bool     s_imu_available = false;

/*============================================================================
 * 静态函数声明
 *============================================================================*/
static void enter_state(chassis_state_t new_state);
static void distance_control_update(void);
static void turn_control_update(void);
static void continuous_control_update(void);

/*============================================================================
 * 状态切换
 *============================================================================*/

/**
 * @brief  进入指定状态, 处理副作用
 * @note   IDLE → 制动+关PID
 *         运动态 → 使能PID
 */
static void enter_state(chassis_state_t new_state)
{
    s_prev_state = s_state;
    s_state = new_state;

    switch (new_state)
    {
    case CHASSIS_STATE_IDLE:
        pid_speed_control_set_target(0, 0, 0, 0);
        pid_enabled = false;
        break;

    case CHASSIS_STATE_DISTANCE:
    case CHASSIS_STATE_TURNING:
    case CHASSIS_STATE_CONTINUOUS:
    case CHASSIS_STATE_DIRECT:
        pid_enabled = true;
        break;

    case CHASSIS_STATE_TUNING:
        /* autotune 自行管理 motor enable/disable */
        break;

    default:
        break;
    }
}

/*============================================================================
 * 距离闭环控制
 *
 * 算法:
 *   剩余距离 → P控制器 → Vx (梯形限速)
 *   偏航误差 → P控制器 → Vy (横移修正) + ω (旋转修正)
 *   麦轮逆运动学 → 4轮目标速度 → 下发给内环PID
 *============================================================================*/
static void distance_control_update(void)
{
    float avg_dist  = encoder_distance_get_average_mm();
    float remaining = s_target_distance_mm - avg_dist;
    float yaw       = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;

    /* 超时检查 */
    if (++s_distance_timeout_cnt > (uint16)(CHASSIS_DISTANCE_TIMEOUT_S * 100))
    {
        uart_protocol_printf("TIMEOUT:%.1f,%.1f\n", avg_dist, remaining);
        enter_state(CHASSIS_STATE_IDLE);
        return;
    }

    /* 到达判定 */
    if (FABS(remaining) < CHASSIS_DISTANCE_THRESHOLD_MM)
    {
        enter_state(CHASSIS_STATE_IDLE);
        uart_protocol_printf("DONE:%.1f,%.1f\n", avg_dist, yaw);
        return;
    }

    /* 距离 → 速度 (P 控制器 + 梯形限速) */
    float vx = s_dist_kp * remaining;
    float cruise = CHASSIS_CRUISE_SPEED_MM_S;
    if      (vx >  cruise) vx =  cruise;
    else if (vx < -cruise) vx = -cruise;

    if (FABS(vx) < CHASSIS_MIN_SPEED_MM_S)
        vx = (vx >= 0.0f) ? CHASSIS_MIN_SPEED_MM_S : -CHASSIS_MIN_SPEED_MM_S;

    /* 偏航修正 */
    float vy    = 0.0f;
    float omega = 0.0f;

    if (s_imu_available)
    {
        float yaw_error = yaw - s_initial_yaw_deg;
        while (yaw_error >  180.0f) yaw_error -= 360.0f;
        while (yaw_error < -180.0f) yaw_error += 360.0f;

        vy = -s_yaw_kp * yaw_error;
        vy = CLAMP(vy, -s_max_speed * 0.5f, s_max_speed * 0.5f);

        omega = -s_yaw_omega_kp * yaw_error;
        omega = CLAMP(omega, -CHASSIS_MAX_OMEGA_DEG_S * 0.5f, CHASSIS_MAX_OMEGA_DEG_S * 0.5f);
    }

    /* 麦轮逆运动学 */
    float wheel_speeds_mm_s[4];
    mecanum_inverse_kinematics(vx, vy, omega, wheel_speeds_mm_s);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds_mm_s, targets);

    /* 下发内环PID */
    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 原地旋转控制
 *
 * 算法:
 *   剩余角度 → P控制器 → ω (角速度限幅)
 *   麦轮纯旋转 → 4轮线速度
 *   注: 不做最短路径归一化, 用户发 turn:270 就转270°
 *============================================================================*/
static void turn_control_update(void)
{
    float yaw       = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
    float remaining = s_target_angle_deg - yaw;

    /* 超时检查 */
    if (++s_turn_timeout_cnt > (uint16)(CHASSIS_TURN_TIMEOUT_S * 100))
    {
        uart_protocol_printf("TURN_TIMEOUT:%.1f,%.1f\n", yaw, remaining);
        enter_state(CHASSIS_STATE_IDLE);
        return;
    }

    /* 到达判定 */
    if (FABS(remaining) < CHASSIS_ANGLE_THRESHOLD_DEG)
    {
        enter_state(CHASSIS_STATE_IDLE);
        uart_protocol_printf("TURN_DONE:%.1f\n", yaw);
        return;
    }

    /* 角度 → 角速度 (P 控制器 + 限幅) */
    float omega = s_turn_kp * remaining;
    omega = CLAMP(omega, -CHASSIS_MAX_OMEGA_DEG_S, CHASSIS_MAX_OMEGA_DEG_S);

    if (FABS(omega) < 5.0f)
        omega = (omega >= 0.0f) ? 5.0f : -5.0f;

    /* 麦轮纯旋转 */
    float wheel_speeds_mm_s[4];
    mecanum_inverse_kinematics(0.0f, 0.0f, omega, wheel_speeds_mm_s);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds_mm_s, targets);

    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 连续运动控制
 *
 * 执行用户指定的 Vx/Vy/ω, 不做位置闭环或偏航修正
 * 用户自行发 stop 停止
 *============================================================================*/
static void continuous_control_update(void)
{
    float wheel_speeds_mm_s[4];
    mecanum_inverse_kinematics(s_move_vx, s_move_vy, s_move_omega, wheel_speeds_mm_s);

    int16 targets[4];
    mecanum_wheel_speeds_to_targets(wheel_speeds_mm_s, targets);

    pid_speed_control_set_target(targets[0], targets[1], targets[2], targets[3]);
}

/*============================================================================
 * 公共 API — 初始化
 *============================================================================*/

uint8 chassis_control_init(void)
{
    uint8 warnings = 0;

    /* ---- PID 速度闭环 (GPIO + PWM + 编码器硬件 + PIT_CH2) ---- */
    pid_speed_control_init();
    uart_protocol_printf("PID speed control: OK\n");

    /* ---- 编码器里程计 ---- */
    encoder_distance_init_all(CHASSIS_WHEEL_DIAMETER_MM,
                              CHASSIS_ENCODER_CPR,
                              PID_PERIOD_MS);
    uart_protocol_printf("Encoder odometry: OK (CPR=%d, wheel=%.1fmm)\n",
                         CHASSIS_ENCODER_CPR, CHASSIS_WHEEL_DIAMETER_MM);

    /* ---- 麦轮运动学 ---- */
    mecanum_kinematics_init(CHASSIS_WHEELBASE_MM, CHASSIS_TRACK_MM, CHASSIS_WHEEL_DIAMETER_MM);
    uart_protocol_printf("Mecanum kinematics: OK (base=%.0f, track=%.0f)\n",
                         CHASSIS_WHEELBASE_MM, CHASSIS_TRACK_MM);

    /* ---- IMU660RA ---- */
    uart_protocol_printf("Initializing IMU660RA...\n");

    if (imu660ra_driver_init() == 0)
    {
        uart_protocol_printf("IMU660RA driver: OK\n");
        uart_protocol_printf("Gyro calibration (%d samples × %dms ≈ %dms)...\n",
                             YAW_CALIB_SAMPLES, IMU660RA_DRIVER_PIT_PERIOD_MS,
                             YAW_CALIB_SAMPLES * IMU660RA_DRIVER_PIT_PERIOD_MS);

        if (imu660ra_yaw_init() == 0)
        {
            s_imu_available = true;
            uart_protocol_printf("IMU yaw calibration: OK (bias=%d)\n", imu660ra_gyro_z_bias);
        }
        else
        {
            uart_protocol_printf("WARN: IMU yaw calibration FAILED! Yaw correction disabled.\n");
            warnings++;
        }
    }
    else
    {
        uart_protocol_printf("WARN: IMU660RA not detected! Yaw correction disabled.\n");
        uart_protocol_printf("      Distance/turn commands will NOT work correctly without IMU.\n");
        warnings++;
    }

    /* ---- PID 自动调参 ---- */
    pid_autotune_init();
    uart_protocol_printf("PID autotune: OK\n");

    /* ---- 初始状态 ---- */
    s_state = CHASSIS_STATE_IDLE;

    uart_protocol_printf("Chassis control: READY (warnings=%d)\n", warnings);
    return warnings;
}

bool chassis_control_imu_available(void)
{
    return s_imu_available;
}

/*============================================================================
 * 公共 API — 主循环更新
 *============================================================================*/

void chassis_control_update(void)
{
    /* ---- 状态机: 外环控制 ---- */
    switch (s_state)
    {
    case CHASSIS_STATE_DISTANCE:
        distance_control_update();
        break;

    case CHASSIS_STATE_TURNING:
        turn_control_update();
        break;

    case CHASSIS_STATE_CONTINUOUS:
        continuous_control_update();
        break;

    case CHASSIS_STATE_TUNING:
        pid_autotune_poll();
        if (autotune.state == TUNE_DONE || autotune.state == TUNE_ABORTED)
        {
            if (autotune.state == TUNE_DONE)
            {
                uart_protocol_printf("TUNE_RESULT:Kp=%.3f,Ki=%.3f,Kd=%.3f,Kf=%.3f\n",
                                     autotune.result.Kp, autotune.result.Ki,
                                     autotune.result.Kd, autotune.result.Kf);
            }
            enter_state(CHASSIS_STATE_IDLE);
        }
        break;

    case CHASSIS_STATE_DIRECT:
    case CHASSIS_STATE_IDLE:
    default:
        break;
    }

    /* ---- 遥测 (50ms 间隔) ---- */
    if (++s_telem_tick >= CHASSIS_TELEM_TICK_MAX)
    {
        s_telem_tick = 0;
        chassis_control_send_telemetry();
    }
}

/*============================================================================
 * 公共 API — 运动指令
 *============================================================================*/

void chassis_control_go(float dist_mm)
{
    if (FABS(dist_mm) < 0.1f)
    {
        uart_protocol_printf("SKIP: distance too small\n");
        return;
    }

    encoder_distance_reset_all();
    if (s_imu_available)
    {
        imu660ra_yaw_reset();
        s_initial_yaw_deg = 0.0f;
    }
    else
    {
        s_initial_yaw_deg = 0.0f;
    }

    s_target_distance_mm   = dist_mm;
    s_distance_timeout_cnt = 0;
    enter_state(CHASSIS_STATE_DISTANCE);

    uart_protocol_printf("GO:%.1f\n", dist_mm);
}

void chassis_control_turn(float angle_deg)
{
    if (FABS(angle_deg) < 0.1f)
    {
        uart_protocol_printf("SKIP: angle too small\n");
        return;
    }

    if (!s_imu_available)
    {
        uart_protocol_printf("ERR: IMU not available! Cannot turn.\n");
        return;
    }

    imu660ra_yaw_reset();
    s_target_angle_deg  = angle_deg;
    s_turn_timeout_cnt  = 0;
    enter_state(CHASSIS_STATE_TURNING);

    uart_protocol_printf("TURN:%.1f\n", angle_deg);
}

void chassis_control_move(float vx, float vy, float omega)
{
    if (FABS(vx) < 0.1f && FABS(vy) < 0.1f && FABS(omega) < 0.1f)
    {
        chassis_control_stop();
        return;
    }

    s_move_vx    = vx;
    s_move_vy    = vy;
    s_move_omega = omega;
    enter_state(CHASSIS_STATE_CONTINUOUS);

    uart_protocol_printf("MOVE:%.1f,%.1f,%.1f\n", vx, vy, omega);
}

void chassis_control_stop(void)
{
    enter_state(CHASSIS_STATE_IDLE);
    uart_protocol_printf("STOP\n");
}

void chassis_control_reset(void)
{
    encoder_distance_reset_all();
    if (s_imu_available) imu660ra_yaw_reset();
    enter_state(CHASSIS_STATE_IDLE);
    uart_protocol_printf("RESET: encoders cleared, yaw=0\n");
}

void chassis_control_direct_target(int16 s1, int16 s2, int16 s3, int16 s4)
{
    pid_speed_control_set_target(s1, s2, s3, s4);
    enter_state(CHASSIS_STATE_DIRECT);
    uart_protocol_printf("TARGET:%d,%d,%d,%d\n", s1, s2, s3, s4);
}

/*============================================================================
 * 公共 API — PID 参数
 *============================================================================*/

void chassis_control_set_pid_kp(float kp)
{
    motor[0].pid.Kp = kp;
    motor[1].pid.Kp = kp;
    motor[2].pid.Kp = kp;
    motor[3].pid.Kp = kp;
    uart_protocol_printf("KP:%.3f\n", kp);
}

void chassis_control_set_pid_ki(float ki)
{
    motor[0].pid.Ki = ki;
    motor[1].pid.Ki = ki;
    motor[2].pid.Ki = ki;
    motor[3].pid.Ki = ki;
    uart_protocol_printf("KI:%.3f\n", ki);
}

void chassis_control_set_pid_kd(float kd)
{
    motor[0].pid.Kd = kd;
    motor[1].pid.Kd = kd;
    motor[2].pid.Kd = kd;
    motor[3].pid.Kd = kd;
    uart_protocol_printf("KD:%.3f\n", kd);
}

void chassis_control_set_pid_kf(float kf)
{
    motor[0].pid.Kf = kf;
    motor[1].pid.Kf = kf;
    motor[2].pid.Kf = kf;
    motor[3].pid.Kf = kf;
    uart_protocol_printf("KF:%.3f\n", kf);
}

/*============================================================================
 * 公共 API — 外环增益
 *============================================================================*/

void chassis_control_set_dist_kp(float kp)
{
    s_dist_kp = kp;
    uart_protocol_printf("DIST_KP:%.3f\n", kp);
}

void chassis_control_set_yaw_kp(float kp)
{
    s_yaw_kp = kp;
    uart_protocol_printf("YAW_KP:%.3f\n", kp);
}

void chassis_control_set_turn_kp(float kp)
{
    s_turn_kp = kp;
    uart_protocol_printf("TURN_KP:%.3f\n", kp);
}

void chassis_control_set_max_speed(float mm_s)
{
    if (mm_s < 10.0f)   mm_s = 10.0f;
    if (mm_s > 2000.0f) mm_s = 2000.0f;
    s_max_speed = mm_s;
    uart_protocol_printf("MAX_SPD:%.1f\n", mm_s);
}

/*============================================================================
 * 公共 API — 自动调参
 *============================================================================*/

void chassis_control_start_autotune(uint8 motor_index)
{
    if (motor_index < 1 || motor_index > 4)
    {
        uart_protocol_printf("ERR: motor index must be 1~4\n");
        return;
    }

    pid_speed_control_set_target(0, 0, 0, 0);
    pid_enabled = false;

    pid_autotune_start(motor_index - 1, 0);
    enter_state(CHASSIS_STATE_TUNING);

    uart_protocol_printf("TUNE_START:motor%d\n", motor_index);
}

void chassis_control_stop_autotune(void)
{
    pid_autotune_stop();
    enter_state(CHASSIS_STATE_IDLE);
    uart_protocol_printf("TUNE_STOP\n");
}

/*============================================================================
 * 公共 API — 状态查询
 *============================================================================*/

chassis_state_t chassis_control_get_state(void)
{
    return s_state;
}

void chassis_control_print_status(void)
{
    float avg_dist = encoder_distance_get_average_mm();
    float yaw = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;

    uart_protocol_printf("=== STATUS ===\n");
    uart_protocol_printf("state:%d avg_dist:%.1f yaw:%.1f imu:%d\n",
                         s_state, avg_dist, yaw, s_imu_available);
    uart_protocol_printf("dist_kp:%.3f yaw_kp:%.3f yaw_omega_kp:%.3f turn_kp:%.3f\n",
                         s_dist_kp, s_yaw_kp, s_yaw_omega_kp, s_turn_kp);
    uart_protocol_printf("max_spd:%.1f cruise:%.1f\n", s_max_speed, CHASSIS_CRUISE_SPEED_MM_S);
    uart_protocol_printf("Kp:%.3f Ki:%.3f Kd:%.3f Kf:%.3f\n",
                         motor[0].pid.Kp, motor[0].pid.Ki,
                         motor[0].pid.Kd, motor[0].pid.Kf);
    uart_protocol_printf("PID: %s\n", pid_enabled ? "ON" : "OFF");
}

/*============================================================================
 * 公共 API — 遥测
 *
 * 格式: state_char,param1,param2,speed0,speed1,speed2,speed3\n
 *
 * state_char:
 *   I=Idle  D=Distance  T=Turning  M=Move  A=Autotune  X=Direct
 *============================================================================*/
void chassis_control_send_telemetry(void)
{
    char  sc = '?';
    float p1 = 0.0f, p2 = 0.0f;
    int16 s0, s1, s2, s3;

    /* 临界区保护 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s0 = motor[0].current_speed;
    s1 = motor[1].current_speed;
    s2 = motor[2].current_speed;
    s3 = motor[3].current_speed;
    __set_PRIMASK(primask);

    switch (s_state)
    {
    case CHASSIS_STATE_IDLE:
        sc = 'I';
        p1 = encoder_distance_get_average_mm();
        p2 = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
        break;

    case CHASSIS_STATE_DISTANCE:
        sc = 'D';
        p1 = s_target_distance_mm - encoder_distance_get_average_mm();
        p2 = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
        break;

    case CHASSIS_STATE_TURNING:
        sc = 'T';
        p1 = s_target_angle_deg - (s_imu_available ? imu660ra_yaw_get_angle() : 0.0f);
        p2 = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
        break;

    case CHASSIS_STATE_CONTINUOUS:
        sc = 'M';
        p1 = s_move_vx;
        p2 = s_imu_available ? imu660ra_yaw_get_angle() : 0.0f;
        break;

    case CHASSIS_STATE_TUNING:
        sc = 'A';
        p1 = (float)autotune.state;
        p2 = (float)autotune.sample_count;
        break;

    case CHASSIS_STATE_DIRECT:
        sc = 'X';
        p1 = (float)motor[0].target_speed;
        p2 = (float)motor[0].current_speed;
        break;

    default:
        break;
    }

    uart_protocol_printf("%c,%.1f,%.1f,%d,%d,%d,%d\n",
                         sc, p1, p2, s0, s1, s2, s3);
}
