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

/* mm_per_pulse = π × 轮径 / (编码器CPR × 齿轮比), 用于把脉冲数转换成毫米 */
/* 齿轮比 70:30 → 车轮转1圈, 编码器转 70/30 = 2.333圈 */
#define MOTION_GEAR_RATIO  (70.0f / 30.0f)
#define MM_PER_PULSE  (3.1415927f * MOTION_WHEEL_DIAMETER_MM / ((float)MOTION_ENCODER_CPR * MOTION_GEAR_RATIO))

/*============================================================================
 * 静态变量 — 状态机
 *============================================================================*/
static motion_state_t   s_state       = MOTION_IDLE;

/*============================================================================
 * 全局变量 — 调试用 (可在 main.c 或调试器中直接读取)
 *============================================================================*/
float motion_debug_traveled_x_mm = 0.0f;   /**< X轴实际位移 mm (前后, 前进为正) */
float motion_debug_traveled_y_mm = 0.0f;   /**< Y轴实际位移 mm (左右, 右移为正) */
float motion_debug_remaining_x_mm = 0.0f;  /**< X轴剩余距离 mm */
float motion_debug_remaining_y_mm = 0.0f;  /**< Y轴剩余距离 mm */

/*============================================================================
 * 静态变量 — 距离控制
 *============================================================================*/
static float    s_target_x_mm          = 0.0f;  /**< X轴目标距离 mm (前后) */
static float    s_target_y_mm          = 0.0f;  /**< Y轴目标距离 mm (左右) */
static float    s_initial_yaw_deg      = 0.0f;
static float    s_heading_hold_target  = 0.0f;  /**< 航向保持目标角 ° (可运行时修改, 运动完成后自动保持此角度) */
static uint16   s_distance_timeout_cnt = 0;

/*============================================================================
 * 静态变量 — 旋转控制
 *============================================================================*/
static float    s_target_angle_deg  = 0.0f;
static uint16   s_turn_timeout_cnt  = 0;
static uint8    s_shake_phase       = 0;      /* 抖动脱困: 0=正常, 1=转开, 2=转回 */
static float    s_shake_saved_target = 0.0f;  /* 抖动脱困: 保存原始目标角度 */
static bool     s_shake_used        = false;   /* 抖动脱困: 本次turn是否已用过 */
static uint16   s_shake_stuck_cnt   = 0;       /* 抖动脱困: 连续卡住周期计数 */

/*============================================================================
 * 静态变量 — 360° 匀速旋转 (motion_turn_around)
 *============================================================================*/
static bool     s_turn_around_active   = false;
static float    s_turn_around_base_yaw = 0.0f;   /* 旋转起始 yaw ° */
static float    s_turn_around_step     = 0.0f;   /* 每步增量 ° (正=CCW, 负=CW) */
static int16    s_turn_around_cnt      = 0;       /* 周期计数 */
static int16    s_turn_around_interval = 0;       /* 每步间隔 (PIT 周期数, 10ms) */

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
static float    s_dist_y_integral = 0.0f;       /**< Y轴距离积分器 (消除稳态横向误差) */
static int8     s_prev_y_sign     = 0;          /**< Y轴剩余距离符号: 用于检测过冲并清除积分 */
static float    s_vx_actual       = 0.0f;       /**< X轴实际输出速度 (渐进加速用, mm/s) */
static float    s_vy_actual       = 0.0f;       /**< Y轴实际输出速度 (渐进加速用, mm/s) */
static float    s_traveled_x_mm   = 0.0f;       /**< 用 current_speed 积分的X位移 mm */
static float    s_traveled_y_mm   = 0.0f;       /**< 用 current_speed 积分的Y位移 mm */

/*============================================================================
 * 静态变量 — 横移PID临时切换
 *  横移时四轮方向不同, 原始PID不对称(Kp差2.5倍)导致车头偏转
 *  纯横移时临时统一四轮PID参数, 运动结束恢复原值, 不影响前进/旋转
 *============================================================================*/
static bool     s_lateral_pid_active = false;
static float    s_orig_kp[4];
static float    s_orig_ki[4];
static float    s_orig_kd[4];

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
        s_turn_integral = 0.0f;   /* 清零转向积分, 防止下次转向残留旧积分 */
        s_stuck_boost    = 0.0f;   /* 清零卡住加力, 防止下次转向残留 */
        s_boost_cooldown = 0;
        s_dist_y_integral = 0.0f; /* 清零Y轴积分, 防止下次移动残留 */
        s_vx_actual       = 0.0f; /* 清零渐进速度, 防止下次移动残留 */
        s_vy_actual       = 0.0f; /* 清零Y轴渐进速度, 防止下次移动残留 */
        s_turn_around_active = false; /* 取消 360° 旋转 */

        /* 恢复原始PID: 横移结束时还原四轮各自的PID参数 */
        if (s_lateral_pid_active)
        {
            uint8 k;
            for (k = 0; k < 4; k++)
            {
                motor[k].pid.Kp = s_orig_kp[k];
                motor[k].pid.Ki = s_orig_ki[k];
                motor[k].pid.Kd = s_orig_kd[k];
            }
            s_lateral_pid_active = false;
        }

        /* 安全停机: 电机目标归零, PID制动 (仅作为超时等异常的安全兜底) */
        pid_enabled = true;
        pid_speed_control_set_target(0, 0, 0, 0);
        break;

    case MOTION_DISTANCE:
        s_vx_actual     = 0.0f;      /* 新运动指令: 渐进加速从零开始 */
        s_vy_actual     = 0.0f;      /* 新运动指令: Y轴渐进加速从零开始 */
        s_traveled_x_mm = 0.0f;      /* 清零积分里程 */
        s_traveled_y_mm = 0.0f;
        s_prev_y_sign   = 0;         /* 重置Y轴过冲检测 */
        pid_enabled = true;
        break;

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
    /* ---- 1. 用 current_speed 积分里程 ---- */
    {
        float s0 = (float)motor[0].current_speed;
        float s1 = (float)motor[1].current_speed;
        float s2 = (float)motor[2].current_speed;
        float s3 = (float)motor[3].current_speed;

        /* X轴(前进): 使用测试工程的实车标定尺度 */
        s_traveled_x_mm += (s0 + s1 + s2 + s3) * MM_PER_PULSE;

        /* Y轴(横移): 对外保持 +Y=右移, 与最终版调用方坐标约定一致 */
        s_traveled_y_mm += (s0 + s3 - s1 - s2) * MM_PER_PULSE;
    }

    float traveled_x = s_traveled_x_mm;
    float traveled_y = s_traveled_y_mm;

    float remaining_x = s_target_x_mm - traveled_x;
    float remaining_y = s_target_y_mm - traveled_y;

    /* 写入调试变量 */
    motion_debug_traveled_x_mm   = traveled_x;
    motion_debug_traveled_y_mm   = traveled_y;
    motion_debug_remaining_x_mm = remaining_x;
    motion_debug_remaining_y_mm = remaining_y;

    /* ---- 2. 超时检查 ---- */
    if (++s_distance_timeout_cnt > (uint16)(MOTION_DISTANCE_TIMEOUT_S * 100))
    {
        s_just_finished = true;
        s_finish_value  = traveled_x;
        s_target_angle_deg = s_heading_hold_target;
        enter_state(MOTION_TURNING);
        return;
    }

    /* ---- 3. 到达判定 — 两轴都进入阈值才完成 ---- */
    bool x_done = (FABS(remaining_x) < MOTION_DISTANCE_THRESHOLD_MM);
    bool y_done = (FABS(remaining_y) < MOTION_DISTANCE_THRESHOLD_MM);

    if (x_done && y_done)
    {
        s_just_finished = true;
        s_finish_value  = traveled_x;
        s_target_angle_deg = s_heading_hold_target;
        enter_state(MOTION_TURNING);
        return;
    }

    /* ---- 4a. X轴 P 控制器 + 抛物线减速 + 非对称斜坡 ---- */
    /* 设计意图:
     *   - 抛物线限速: 离目标越近, 允许的最高速度越低, 确保到达时速度趋近零
     *   - 加速用 RAMP_STEP(15): 平滑启动, 防止四轮启动不同步
     *   - 刹车用 BRAKE_STEP(40): 快速制动, 防止惯性冲过头
     *   - 不使用硬限制截断: 避免目标突变导致内环PID跟踪失败 */
    float vx_target = s_dist_kp * remaining_x;

    /* 减速区: 抛物线限速 v_max = sqrt(2*a*d), 确保到达目标时速度趋近零 */
    if (FABS(remaining_x) < MOTION_DECEL_ZONE_MM)
    {
        /* 牛顿迭代求 sqrt(2 * DECEL_ACCEL * |remaining|) */
        float inner = 2.0f * MOTION_DECEL_ACCEL * FABS(remaining_x);
        float v_max = 0.0f;
        if (inner > 0.0f)
        {
            v_max = inner;
            v_max = (v_max + inner / v_max) * 0.5f;
            v_max = (v_max + inner / v_max) * 0.5f;
            v_max = (v_max + inner / v_max) * 0.5f;
        }
        if (FABS(vx_target) > v_max)
            vx_target = (vx_target >= 0.0f) ? v_max : -v_max;
    }

    /* X轴独立限幅: 不超过巡航速度 */
    float cruise = s_max_speed;
    if (cruise > MOTION_CRUISE_SPEED_MM_S) cruise = MOTION_CRUISE_SPEED_MM_S;
    if (vx_target >  cruise) vx_target =  cruise;
    if (vx_target < -cruise) vx_target = -cruise;

    /* 最低速度保障: 远离目标时不低于100mm/s, 避免低速摩擦卡顿 */
    if (FABS(vx_target) < 100.0f && FABS(remaining_x) > MOTION_DISTANCE_THRESHOLD_MM)
    {
        vx_target = (vx_target >= 0.0f) ? 100.0f : -100.0f;
    }

    /* 非对称斜坡: 加速用 RAMP_STEP, 刹车用 BRAKE_STEP */
    float vx_delta = vx_target - s_vx_actual;
    if (vx_delta >  MOTION_VX_RAMP_STEP_MM_S)  vx_delta =  MOTION_VX_RAMP_STEP_MM_S;
    if (vx_delta < -MOTION_VX_BRAKE_STEP_MM_S) vx_delta = -MOTION_VX_BRAKE_STEP_MM_S;
    s_vx_actual += vx_delta;

    float vx = s_vx_actual;

    /* ---- 4b. Y轴 PI + 最低速 + 斜坡 (横移主通道, 需比前进更大推力) ---- */
    float vy_target = 0.0f;

    if (FABS(remaining_y) >= MOTION_Y_DEADZONE_MM)
    {
        /* 过冲后立即清积分, 避免残留积分阻碍反向修正 */
        {
            int8 cur_sign = (remaining_y > 0.0f) ? 1 : -1;
            if (s_prev_y_sign != 0 && cur_sign != s_prev_y_sign)
            {
                s_dist_y_integral = 0.0f;
            }
            s_prev_y_sign = cur_sign;
        }

        /* P 项 */
        vy_target = s_dist_kp * remaining_y;

        /* I 项: 小比例积分, 消除稳态误差; 钳位防拧头时顶满 */
        s_dist_y_integral += remaining_y;
        {
            float y_int_clamp = MOTION_Y_MAX_SPEED_MM_S / (s_dist_kp * MOTION_Y_KI_RATIO + 0.0001f);
            if (s_dist_y_integral >  y_int_clamp) s_dist_y_integral =  y_int_clamp;
            if (s_dist_y_integral < -y_int_clamp) s_dist_y_integral = -y_int_clamp;
        }
        vy_target += s_dist_kp * MOTION_Y_KI_RATIO * s_dist_y_integral;

        /* Y 上限 */
        if (vy_target >  MOTION_Y_MAX_SPEED_MM_S) vy_target =  MOTION_Y_MAX_SPEED_MM_S;
        if (vy_target < -MOTION_Y_MAX_SPEED_MM_S) vy_target = -MOTION_Y_MAX_SPEED_MM_S;

        /* 近目标减速: 与 X 轴类似, 限制最大 |vy|, 改善横移到位、减小超冲 */
        if (FABS(remaining_y) < MOTION_Y_DECEL_ZONE_MM)
        {
            float y_inner = 2.0f * MOTION_DECEL_ACCEL * FABS(remaining_y);
            float y_vmax = 0.0f;
            if (y_inner > 0.0f)
            {
                y_vmax = y_inner;
                y_vmax = (y_vmax + y_inner / y_vmax) * 0.5f;
                y_vmax = (y_vmax + y_inner / y_vmax) * 0.5f;
                y_vmax = (y_vmax + y_inner / y_vmax) * 0.5f;
            }
            if (y_vmax > MOTION_Y_MAX_SPEED_MM_S)
                y_vmax = MOTION_Y_MAX_SPEED_MM_S;
            if (FABS(vy_target) > y_vmax)
                vy_target = (vy_target >= 0.0f) ? y_vmax : -y_vmax;
        }

        /* 远离目标时强制最低横移速度, 克服静摩擦 (对齐 X 轴思路) */
        if (FABS(vy_target) < MOTION_Y_MIN_SPEED_MM_S
            && FABS(remaining_y) > MOTION_Y_DECEL_ZONE_MM)
        {
            vy_target = (vy_target >= 0.0f) ? MOTION_Y_MIN_SPEED_MM_S
                                            : -MOTION_Y_MIN_SPEED_MM_S;
        }
    }
    else
    {
        /* 死区内: 目标归零, 清积分 */
        s_dist_y_integral = 0.0f;
        vy_target = 0.0f;
    }

    /* Y 轴斜坡: 加速/刹车独立限速, 避免目标突变导致内环跟丢 */
    {
        float vy_delta = vy_target - s_vy_actual;
        if (vy_delta >  MOTION_Y_RAMP_STEP_MM_S)  vy_delta =  MOTION_Y_RAMP_STEP_MM_S;
        if (vy_delta < -MOTION_Y_BRAKE_STEP_MM_S) vy_delta = -MOTION_Y_BRAKE_STEP_MM_S;
        s_vy_actual += vy_delta;
    }
    float vy = s_vy_actual;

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

        /* 纯横移 (|vx|小) 时收紧 omega, 防止偏航环把四轮目标撕成"一边转一边蹭" */
        if (FABS(vx) < 200.0f && FABS(vy) > 50.0f)
        {
            omega = CLAMP(omega, -MOTION_Y_OMEGA_LIMIT_DEG_S, MOTION_Y_OMEGA_LIMIT_DEG_S);
        }
    }

    /* ---- 5b. 纯横移时临时统一四轮PID, 消除车头偏转 ---- */
    {
        /* 阈值放宽到200: yaw修正会产生R_x偏差导致vx增大, 原30太紧会关掉横移PID覆盖形成恶性循环 */
        bool is_lateral = (FABS(vx) < 200.0f && FABS(vy) > 50.0f);

        if (is_lateral && !s_lateral_pid_active)
        {
            /* 进入横移: 保存原始PID, 统一为横移参数 */
            uint8 k;
            for (k = 0; k < 4; k++)
            {
                s_orig_kp[k] = motor[k].pid.Kp;
                s_orig_ki[k] = motor[k].pid.Ki;
                s_orig_kd[k] = motor[k].pid.Kd;
                motor[k].pid.Kp = MOTION_LATERAL_KP;
                motor[k].pid.Ki = MOTION_LATERAL_KI;
                motor[k].pid.Kd = MOTION_LATERAL_KD;
            }
            s_lateral_pid_active = true;
        }
        else if (!is_lateral && s_lateral_pid_active)
        {
            /* 退出横移: 恢复原始PID */
            uint8 k;
            for (k = 0; k < 4; k++)
            {
                motor[k].pid.Kp = s_orig_kp[k];
                motor[k].pid.Ki = s_orig_ki[k];
                motor[k].pid.Kd = s_orig_kd[k];
            }
            s_lateral_pid_active = false;
        }
    }

    /* ---- 6. 麦轮逆运动学 → 下发内环 PID ---- */
    /* 测试工程在 D: 入口先取反、运动学前再取反; 此处等价变换后保持 +Y=右移 */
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
            && s_stuck_boost < 400.0f
            && FABS(remaining) > MOTION_ANGLE_THRESHOLD_DEG
            && FABS(omega) > 0.5f)
        {
            /* 阶段1: 真正卡住(非振荡过零) — 缓慢积蓄力量, 上限600°/s */
            s_stuck_boost += 2.0f;
            if (s_stuck_boost > 400.0f) s_stuck_boost = 400.0f;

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
            s_stuck_boost -= 30.0f;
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

    /* 初始状态: 目标航向 = 0° (上电朝向) */
    s_initial_yaw_deg = 0.0f;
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
    /* 调试: 每秒打印一次当前状态 */
    /* ---- 360° 匀速旋转: 每隔 interval 周期, 目标角度递增/递减 step ° ---- */
    if (s_turn_around_active && s_state == MOTION_TURNING)
    {
        s_turn_around_cnt++;
        if (s_turn_around_cnt >= s_turn_around_interval)
        {
            s_turn_around_cnt = 0;
            s_turn_around_base_yaw += s_turn_around_step;

            float total = s_turn_around_base_yaw - s_heading_hold_target;
            if (FABS(total) >= 359.0f)
            {
                /* 360° 转完 → 立即停止递增, 只做一次精确到位 */
                s_turn_around_active = false;
                motion_control_turn(s_heading_hold_target);
            }
            else
            {
                /* 更新目标角 (下一段 30°) */
                s_target_angle_deg = s_turn_around_base_yaw;
                s_turn_timeout_cnt = 0;
            }
        }
    }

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

    case MOTION_IDLE:
        /* 安全兜底: 仅超时等异常情况进入, 电机目标归零 */
        pid_speed_control_set_target(0, 0, 0, 0);
        break;

    case MOTION_DIRECT:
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

    /* 积分里程在 enter_state(MOTION_DISTANCE) 中清零 */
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
    if (!s_turn_around_active)
        s_heading_hold_target = angle_deg;   /* 同步航向保持目标 (turn_around 期间不覆盖) */
    s_turn_timeout_cnt  = 0;
    s_turn_integral     = 0.0f;   /* 新转向指令: 清零积分, 从零开始累积 */
    s_stuck_boost       = 0.0f;   /* 清零卡住加力: 新指令从零开始 */
    s_boost_cooldown    = 0;
    s_turn_dir_lock     = 0;      /* 重置方向锁: 新指令重新判断方向 */
    s_shake_phase       = 0;      /* 重置抖动脱困: 新指令从零开始 */
    s_shake_used        = false;  /* 重置抖动标志: 新指令允许抖动 */
    s_shake_stuck_cnt   = 0;     /* 重置卡住计数 */
    s_just_finished     = false;
    enter_state(MOTION_TURNING);

    return 0;
}

uint8 motion_turn_around(uint8 direction)
{
    if (direction != 1 && direction != 2)
        return 1;

    if (!s_imu_available)
        return 2;

    float yaw = imu660ra_yaw_get_angle();

    /* 记录起始 yaw, 用于转完后航向保持 */
    s_heading_hold_target = yaw;

    /* 插值递增: 每隔 interval 个周期, 目标角度增加/减少 step °
       顺时针: step=-30, 逆时针: step=+30
       360° / 30° = 12 步, 每步 500ms → 总计 6 秒转完一圈 */
    s_turn_around_base_yaw = yaw;
    s_turn_around_step     = (direction == 1) ? -MOTION_TURN_AROUND_STEP_DEG : MOTION_TURN_AROUND_STEP_DEG;
    s_turn_around_interval = MOTION_TURN_AROUND_INTERVAL;
    s_turn_around_cnt      = 0;
    s_turn_around_active   = true;

    /* 发送第一个小角度目标, 启动 turn 控制器 */
    float first_target = yaw + s_turn_around_step;
    motion_control_turn(first_target);

    return 0;
}

/*============================================================================
 * 卡死检测与重试 — 在ISR中调用
 * 条件: 转向状态下, 任一电机target>30且无速度, 且角度差>1°
 * 动作: 重新执行 motion_control_turn(target)
 *============================================================================*/
void motion_control_turn_stuck_check(void)
{
    if (s_state != MOTION_TURNING) return;
    if (!s_imu_available) return;

    /* 条件1: 四个轮子中有target>30且无速度的 */
    bool has_stuck_motor = false;
    for (uint8 i = 0; i < 4; i++)
    {
        int16 t = motor[i].target_speed;
        if (t < 0) t = -t;
        if (t > 30 && motor[i].current_speed == 0)
        {
            has_stuck_motor = true;
            break;
        }
    }
    if (!has_stuck_motor) return;

    /* 条件2: 实际方向与目标方向相差超过1° */
    float yaw = imu660ra_yaw_get_angle();
    float diff = s_target_angle_deg - yaw;
    while (diff >  180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    if (FABS(diff) <= 1.0f) return;

    /* 同时满足: 重发目标 */
    motion_control_turn(s_target_angle_deg);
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

void motion_control_set_heading_hold_target(float angle_deg)
{
    s_heading_hold_target = angle_deg;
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
        float rx = s_target_x_mm - s_traveled_x_mm;
        float ry = s_target_y_mm - s_traveled_y_mm;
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
        float rx = s_target_x_mm - s_traveled_x_mm;
        float ry = s_target_y_mm - s_traveled_y_mm;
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

/*============================================================================
 * 横移距离兼容接口
 *============================================================================*/
float motion_control_correct_y_distance(float target_y_mm)
{
    /* 测试工程使用原始目标距离，不再叠加旧的逐格查表校正。 */
    return target_y_mm;
}
