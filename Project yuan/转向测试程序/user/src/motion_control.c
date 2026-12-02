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
static float    s_target_x_mm          = 0.0f;  /**< X轴目标距离 mm (前后) */
static float    s_target_y_mm          = 0.0f;  /**< Y轴目标距离 mm (左右) */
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
static float    s_turn_ki       = MOTION_TURN_KI_DEFAULT;
static float    s_turn_kd       = MOTION_TURN_KD_DEFAULT;
static float    s_turn_integral = 0.0f;         /**< 转向积分器 (°·cycles, 用于克服静摩擦) */
static int8     s_turn_dir_lock = 0;            /**< ±180°死点方向锁定: 0=未锁, +1=CCW, -1=CW */
static float    s_stuck_boost   = 0.0f;         /**< 卡住加力: 脉冲式静摩擦补偿 (°/s) */
static uint16   s_boost_cooldown = 0;           /**< 冷却计数: 衰减完后等待的周期数, 防止振荡时反复触发 */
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
        s_turn_integral = 0.0f;   /* 清零转向积分, 防止下次转向残留旧积分 */
        s_stuck_boost    = 0.0f;   /* 清零卡住加力, 防止下次转向残留 */
        s_boost_cooldown = 0;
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
 * 距离闭环控制 — X轴(前后) + Y轴(左右) 双轴同时控制
 *
 * 里程反馈:
 *   X轴: avg = (d0+d1+d2+d3)/4           四轮均值 = 前后位移
 *   Y轴: lat = ((d1+d3)-(d0+d2))/4       左右轮差 = 横位移
 *
 * 速度输出:
 *   vx = P(remaining_x),  vy = P(remaining_y)  两轴独立P控制
 *   合速度限幅: sqrt(vx²+vy²) ≤ cruise
 *
 * 偏航锁定:
 *   omega = -Kp × (current_yaw − initial_yaw), 保持起步朝向不变
 *
 * 到达判定:
 *   |remaining_x| < 3mm 且 |remaining_y| < 3mm 同时满足时完成
 *============================================================================*/
static void distance_control_update(void)
{
    /* ---- 1. 读取双轴里程反馈 ---- */
    float d0 = encoder_distance_get_mm(0);
    float d1 = encoder_distance_get_mm(1);
    float d2 = encoder_distance_get_mm(2);
    float d3 = encoder_distance_get_mm(3);

    float traveled_x = (d0 + d1 + d2 + d3) * 0.25f;          /* 四轮均值 = 前后位移 */
    float traveled_y = ((d1 + d3) - (d0 + d2)) * 0.25f;      /* 左右轮差 = 横位移   */

    float remaining_x = s_target_x_mm - traveled_x;
    float remaining_y = s_target_y_mm - traveled_y;

    /* ---- 2. 超时检查 ---- */
    if (++s_distance_timeout_cnt > (uint16)(MOTION_DISTANCE_TIMEOUT_S * 100))
    {
        s_just_finished = true;
        s_finish_value  = traveled_x;
        enter_state(MOTION_IDLE);
        return;
    }

    /* ---- 3. 到达判定 — 两轴都进入 <3mm 死区才完成 ---- */
    bool x_done = (FABS(remaining_x) < MOTION_DISTANCE_THRESHOLD_MM);
    bool y_done = (FABS(remaining_y) < MOTION_DISTANCE_THRESHOLD_MM);

    if (x_done && y_done)
    {
        s_just_finished = true;
        s_finish_value  = traveled_x;
        enter_state(MOTION_IDLE);
        return;
    }

    /* ---- 4. 双轴独立 P 控制器 ---- */
    float vx = s_dist_kp * remaining_x;
    float vy = s_dist_kp * remaining_y;

    /* 合速度限幅: 保证合成速度不超过巡航速度 */
    float cruise = s_max_speed;
    if (cruise > MOTION_CRUISE_SPEED_MM_S) cruise = MOTION_CRUISE_SPEED_MM_S;

    float speed_sq = vx * vx + vy * vy;
    if (speed_sq > cruise * cruise)
    {
        float speed_mag = vx * vx + vy * vy;
        /* 用牛顿迭代近似 sqrt: 对嵌入式友好, 避免浮点 sqrtf 开销 */
        float scale = cruise;
        /* 简单迭代2次足够精度 */
        scale = (scale + speed_mag / scale) * 0.5f;
        scale = (scale + speed_mag / scale) * 0.5f;
        float ratio = cruise / scale;
        vx *= ratio;
        vy *= ratio;
    }

    /* 最小速度强制 (逐轴, 近终点豁免): 最后5mm让P自然衰减 */
    if (FABS(vx) < MOTION_MIN_SPEED_MM_S && FABS(remaining_x) > 5.0f)
    {
        vx = (vx >= 0.0f) ? MOTION_MIN_SPEED_MM_S : -MOTION_MIN_SPEED_MM_S;
    }
    if (FABS(vy) < MOTION_MIN_SPEED_MM_S && FABS(remaining_y) > 5.0f)
    {
        vy = (vy >= 0.0f) ? MOTION_MIN_SPEED_MM_S : -MOTION_MIN_SPEED_MM_S;
    }

    /* ---- 5. 偏航锁定 — 保持起步朝向不变 ---- */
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
        if (yaw_error >  180.0f) yaw_error -= 360.0f;
        if (yaw_error < -180.0f) yaw_error += 360.0f;

        /* omega 修正车身朝向, 保持与起步时一致 */
        omega = -s_yaw_omega_kp * yaw_error;
        omega = CLAMP(omega, -MOTION_MAX_OMEGA_DEG_S * 0.5f, MOTION_MAX_OMEGA_DEG_S * 0.5f);
    }

    /* ---- 6. 麦轮逆运动学 → 下发内环 PID ---- */
    /* vx/vy 来自双轴距离控制器, omega 来自偏航锁定, 三者合成后下发 */
    /* 取反omega: 补偿 motor_set_output 对电机2/3的 duty 反转 */
    float wheel_speeds[4];
    mecanum_inverse_kinematics(vx, vy, -omega, wheel_speeds);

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
    float remaining = s_target_angle_deg - yaw;
    while (remaining >  180.0f) remaining -= 360.0f;
    while (remaining < -180.0f) remaining += 360.0f;

    /* ±180°死点修复: 当remaining恰好在±180°边界时, IMU噪声会导致符号翻转,
     * 小车在正转/反转之间疯狂切换. 解决: 首次进入死区时锁定方向, 持续转同方向. */
    if (FABS(remaining) > 175.0f)
    {
        if (s_turn_dir_lock == 0)
        {
            s_turn_dir_lock = (remaining >= 0.0f) ? 1 : -1;
        }
        /* 强制remaining符号与锁定方向一致 */
        if (s_turn_dir_lock > 0 && remaining < 0.0f)
        {
            remaining += 360.0f;
        }
        else if (s_turn_dir_lock < 0 && remaining > 0.0f)
        {
            remaining -= 360.0f;
        }
    }
    else
    {
        s_turn_dir_lock = 0;  /* 离开死区, 解锁 */
    }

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

    /* 角度 → 角速度 (PI 控制器 + 积分分离 + 抗饱和 + 限幅) */

    /* 积分策略: 仅在电机卡住时累积(克服静摩擦), 电机转动时清零积分(P控制足够).
     * 这样积分只在"推不动"时发力, 一旦车动了就退场, 避免过冲振荡. */
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        float avg_spd = (float)((int32)motor[0].current_speed
                              + (int32)motor[1].current_speed
                              + (int32)motor[2].current_speed
                              + (int32)motor[3].current_speed) / 4.0f;
        __set_PRIMASK(pm);

        bool motor_stuck = (FABS(avg_spd) < 2.0f);

        if (motor_stuck)
        {
            s_turn_integral += remaining;  /* 卡住 → 积分累积, 逐步增大omega */
        }
        else
        {
            s_turn_integral = 0.0f;        /* 在转 → 清零积分, 纯P控制平滑到位 */
        }
    }

    /* 积分抗饱和钳位: 限制积分器贡献在 ±INTEGRAL_LIMIT 范围内 */
    float int_clamp = MOTION_TURN_INTEGRAL_LIMIT / s_turn_ki;
    if (s_turn_integral >  int_clamp) s_turn_integral =  int_clamp;
    if (s_turn_integral < -int_clamp) s_turn_integral = -int_clamp;

    /* D 项已禁用: IMU噪声经微分放大100倍(÷0.01s), 且在±180°边界产生巨大尖峰,
     * 反而加剧振荡. 仅保留 PI 控制. */

    /* PI 合成输出 */
    float omega = s_turn_kp * remaining + s_turn_ki * s_turn_integral;
    omega = CLAMP(omega, -MOTION_MAX_OMEGA_DEG_S, MOTION_MAX_OMEGA_DEG_S);

    /* 卡住加力 — 脉冲式静摩擦补偿 (带冷却防振荡):
     *
     * 阶段1 卡住积蓄: 电机持续不动→stuck_boost每周期+2(上限200)+外环积分同步增长.
     *         约1.5秒后合力足够大→电机突破静摩擦(target≈120→内环输出≈15%).
     * 阶段2 快速衰减: 电机动了→stuck_boost每周期-5, 24周期(0.24秒)归零.
     *         衰减期间不重新触发boost, 避免"短暂过零→误判为卡住→再触发"的死循环.
     * 阶段3 冷却期:   衰减完后等待300周期(3秒)不触发boost, 让外环PI自然收敛.
     *         冷却期间只有外环PI做修正(力度小, 不会引起大幅振荡).
     *
     * 为什么需要冷却期: boost力度大(target≈74), 如果衰减完后立刻允许重新触发,
     *         车在目标附近来回摆动时每次过零都会重新触发boost→永远振荡.
     *         冷却3秒让外环PI把车慢慢拉到目标附近, 之后即使再卡住,
     *         remaining已经很小, PI输出也小, 不容易再次大幅过冲. */
    {
        uint32_t pm2 = __get_PRIMASK();
        __disable_irq();
        float avg_spd2 = (float)((int32)motor[0].current_speed
                              + (int32)motor[1].current_speed
                              + (int32)motor[2].current_speed
                              + (int32)motor[3].current_speed) / 4.0f;
        __set_PRIMASK(pm2);

        bool motor_stuck = (FABS(avg_spd2) < 2.0f);

        if (motor_stuck && s_boost_cooldown == 0
            && s_stuck_boost < 200.0f
            && FABS(remaining) > MOTION_ANGLE_THRESHOLD_DEG
            && FABS(omega) > 0.5f)
        {
            /* 阶段1: 真正卡住(非振荡过零) — 缓慢积蓄力量, 上限200°/s(target≈120) */
            s_stuck_boost += 2.0f;
            if (s_stuck_boost > 200.0f) s_stuck_boost = 200.0f;

            /* 保证omega至少达到stuck_boost */
            if (omega > 0.0f && omega < s_stuck_boost)
                omega = s_stuck_boost;
            else if (omega < 0.0f && omega > -s_stuck_boost)
                omega = -s_stuck_boost;

            float boost_limit = MOTION_MAX_OMEGA_DEG_S + s_stuck_boost;
            omega = CLAMP(omega, -boost_limit, boost_limit);
        }
        else if (!motor_stuck && s_stuck_boost > 0.0f)
        {
            /* 阶段2: 电机动了 → 快速衰减boost */
            s_stuck_boost -= 5.0f;
            if (s_stuck_boost <= 0.0f)
            {
                s_stuck_boost = 0.0f;
                s_boost_cooldown = 300;  /* 衰减完 → 进入冷却期 */
            }

            if (s_stuck_boost > 0.0f)
            {
                if (omega > 0.0f && omega < s_stuck_boost)
                    omega = s_stuck_boost;
                else if (omega < 0.0f && omega > -s_stuck_boost)
                    omega = -s_stuck_boost;

                float boost_limit = MOTION_MAX_OMEGA_DEG_S + s_stuck_boost;
                omega = CLAMP(omega, -boost_limit, boost_limit);
            }
        }
        else
        {
            /* 阶段3: 冷却期 — 仅衰减计数, 不触发boost, 不修改omega */
            if (s_boost_cooldown > 0) s_boost_cooldown--;

            /* 衰减中但电机又停了 → 继续衰减, 不重新触发 */
            if (s_stuck_boost > 0.0f)
            {
                s_stuck_boost -= 5.0f;
                if (s_stuck_boost <= 0.0f)
                {
                    s_stuck_boost = 0.0f;
                    s_boost_cooldown = 300;
                }

                if (s_stuck_boost > 0.0f)
                {
                    if (omega > 0.0f && omega < s_stuck_boost)
                        omega = s_stuck_boost;
                    else if (omega < 0.0f && omega > -s_stuck_boost)
                        omega = -s_stuck_boost;

                    float boost_limit = MOTION_MAX_OMEGA_DEG_S + s_stuck_boost;
                    omega = CLAMP(omega, -boost_limit, boost_limit);
                }
            }
        }
    }

    /* 到位死区: 误差<1°时直接输出零, 不再尝试修正.
     * 0.0x°的误差产生的omega太小, 电机推不动 → 积分累积 → 微动 → 积分清零 → 循环抖动.
     * 直接截断: 1°以内认为"够准了", 输出零让电机安静. */
    if (FABS(remaining) < MOTION_ANGLE_THRESHOLD_DEG)
    {
        omega = 0.0f;
        s_turn_integral = 0.0f;
    }

    /* 最小角速度平滑补偿 (替代原硬阈值): 近目标线性衰减, 远目标保持最小值.
     * remaining=5° → min_omega=10°/s; remaining=1° → min_omega=2°/s (自然衰减).
     * 避免硬阈值10°/s造成的过冲振荡. */
    if (FABS(omega) < 10.0f && FABS(remaining) > MOTION_ANGLE_THRESHOLD_DEG)
    {
        float min_omega = 10.0f * CLAMP(FABS(remaining) / 5.0f, 0.0f, 1.0f);
        if (FABS(omega) < min_omega)
        {
            omega = (omega >= 0.0f) ? min_omega : -min_omega;
        }
    }

    /* 麦轮纯旋转
     * 取反omega: motor_set_output 对电机2/3做了 duty=-duty,
     * 导致运动学ω符号翻转(+ω变成顺时针而非逆时针).
     * 这里取反补偿, 使控制器ω>0(逆时针)正确产生逆时针旋转. */
    float wheel_speeds[4];
    mecanum_inverse_kinematics(0.0f, 0.0f, -omega, wheel_speeds);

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
    mecanum_inverse_kinematics(s_move_vx, s_move_vy, -s_move_omega, wheel_speeds);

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
		//个性化转向环参数
		motion_control_set_turn_kp(3.0);
		motion_control_set_turn_ki(0.2);
		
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

uint8 motion_control_go_xy(float dist_x_mm, float dist_y_mm)
{
    /* 两个方向都太小 → 忽略 */
    if (FABS(dist_x_mm) < 0.1f && FABS(dist_y_mm) < 0.1f)
        return 1;

    if (!s_imu_available)
    {
        s_initial_yaw_deg = 0.0f;
        return 2;   /* 移动必须依赖 IMU 锁定朝向 */
    }

    encoder_distance_reset_all();
    /* 软重置: 只记录当前角度作为基准, 不调用 imu_reset() 破坏滤波器收敛 */
    s_initial_yaw_deg = imu660ra_yaw_get_angle();

    s_target_x_mm          = dist_x_mm;
    s_target_y_mm          = dist_y_mm;
    s_distance_timeout_cnt = 0;
    s_just_finished        = false;
    enter_state(MOTION_DISTANCE);

    return 0;
}

uint8 motion_control_go(float dist_mm)
{
    return motion_control_go_xy(dist_mm, 0.0f);
}

uint8 motion_control_go_y(float dist_mm)
{
    return motion_control_go_xy(0.0f, dist_mm);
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
    s_turn_integral     = 0.0f;   /* 新转向指令: 清零积分, 从零开始累积 */
    s_stuck_boost       = 0.0f;   /* 清零卡住加力: 新指令从零开始 */
    s_boost_cooldown    = 0;
    s_turn_dir_lock     = 0;      /* 重置方向锁: 新指令重新判断方向 */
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
void motion_control_set_turn_ki(float ki)  { s_turn_ki = ki; }
void motion_control_set_turn_kd(float kd)  { s_turn_kd = kd; }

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
    {
        /* 返回双轴剩余距离的合向量模长, 单轴时等价于该轴剩余距离 */
        float d0 = encoder_distance_get_mm(0);
        float d1 = encoder_distance_get_mm(1);
        float d2 = encoder_distance_get_mm(2);
        float d3 = encoder_distance_get_mm(3);
        float rx = s_target_x_mm - (d0 + d1 + d2 + d3) * 0.25f;
        float ry = s_target_y_mm - ((d1 + d3) - (d0 + d2)) * 0.25f;
        /* 近似 sqrt(rx²+ry²): 牛顿迭代 */
        float mag_sq = rx * rx + ry * ry;
        if (mag_sq < 0.01f) return 0.0f;
        float mag = (mag_sq + 1.0f) * 0.5f;
        mag = (mag + mag_sq / mag) * 0.5f;
        mag = (mag + mag_sq / mag) * 0.5f;
        return mag;
    }

    case MOTION_TURNING:
        if (s_imu_available)
        {
            /* 绝对定位模式: remaining = target − yaw, 最短路径修正 */
            float yaw = imu660ra_yaw_get_angle();
            float remaining = s_target_angle_deg - yaw;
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
    {
        float d0 = encoder_distance_get_mm(0);
        float d1 = encoder_distance_get_mm(1);
        float d2 = encoder_distance_get_mm(2);
        float d3 = encoder_distance_get_mm(3);
        float rx = s_target_x_mm - (d0 + d1 + d2 + d3) * 0.25f;
        float ry = s_target_y_mm - ((d1 + d3) - (d0 + d2)) * 0.25f;
        float mag_sq = rx * rx + ry * ry;
        if (mag_sq < 0.01f) { t->remaining = 0.0f; }
        else {
            float mag = (mag_sq + 1.0f) * 0.5f;
            mag = (mag + mag_sq / mag) * 0.5f;
            mag = (mag + mag_sq / mag) * 0.5f;
            t->remaining = mag;
        }
        break;
    }

    case MOTION_TURNING:
        if (s_imu_available)
        {
            /* 绝对定位模式: remaining = target − yaw, 最短路径修正 */
            float yaw = imu660ra_yaw_get_angle();
            float remaining = s_target_angle_deg - yaw;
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
