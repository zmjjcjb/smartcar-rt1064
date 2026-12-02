/*********************************************************************************************************************
 * 文件名称          pid_speed_control
 * 功能描述          基于编码器反馈的 4路独立 PID 速度闭环控制 实现文件
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式)
 *
 * 控制流程:
 *   PIT 中断 (10ms) → pid_speed_control_update()
 *     ├─ 读 4 路编码器 → 计算当前速度 (脉冲数/控制周期)
 *     ├─ 对每路执行 PID 计算 → 输出占空比
 *     └─ 更新 GPIO 方向 + PWM 占空比
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-01        Claude Code       first version
 ********************************************************************************************************************/

#include "pid_speed_control.h"


/*============================================================================
 * 静态全局变量
 *============================================================================*/

/* 4 路电机状态 (索引 0=电机1, 1=电机2, 2=电机3, 3=电机4)
   volatile: motor[] 由 PIT ISR (读) 和主循环 (写) 共享, 禁止编译器缓存 */
volatile motor_state_t motor[4];
volatile bool pid_enabled = false;      /* volatile: ISR 读, 主循环写 */

/*============================================================================
 * 静态函数声明 (仅本文件内使用)
 *============================================================================*/

/**
 * @brief  设置单个电机的方向与速度
 * @param  motor_index  电机索引 (0~3)
 * @param  duty         占空比 (-100 ~ +100)
 *                      正数=正转, 负数=反转, 零=制动
 */
static void motor_set_output(uint8 motor_index, int16 duty);

/**
 * @brief  对单个电机执行一次 PID 计算
 * @param  m             电机状态指针
 * @param  target_speed  目标速度 (编码脉冲/控制周期)
 * @param  current_speed 当前实测速度 (编码脉冲/控制周期)
 * @return int16         计算后的占空比 (-100 ~ +100)
 */
static int16 pid_compute(volatile pid_controller_t *pid, int16 target_speed, int16 current_speed);

/**
 * @brief  参考输入整形: 把目标速度的"降速段"整形成匀减速斜坡
 * @param  active   当前整形后的目标 (上一周期的 active_target)
 * @param  command  上位机/外环下发的原始目标 (target_speed)
 * @return int16    本周期新的 active_target
 *
 * 规则:
 *   - 同向且幅值增大 (升速): 即时跳到 command —— 完全保留原有的升速表现。
 *   - 同向幅值减小 (降速) 或 反向 (跨零): 每周期最多朝 command 移动 TARGET_DECEL_STEP,
 *     使突然的降速指令变成柔和的匀减速斜坡, 让积分器有时间收敛到新稳态 → 消除降速超调。
 *     反向时先匀减速到 0, 越过 0 后即变为"升速"再即时反向加速。
 */
static int16 shape_decel_target(int16 active, int16 command);

/*============================================================================
 * 电机引脚表 (便于循环操作)
 * 索引 0~3 对应 电机1~4
 *============================================================================*/
static const gpio_pin_enum   MOTOR_DIR_PINS[4] = { MOTOR1_DIR, MOTOR2_DIR, MOTOR3_DIR, MOTOR4_DIR };
static const pwm_channel_enum MOTOR_PWM_PINS[4] = { MOTOR1_PWM, MOTOR2_PWM, MOTOR3_PWM, MOTOR4_PWM };
static const encoder_index_enum ENCODER_IDX[4] = { ENCODER_1,  ENCODER_2,  ENCODER_3,  ENCODER_4  };
static const encoder_channel1_enum ENC_A_PINS[4] = { ENCODER_1_A, ENCODER_2_A, ENCODER_3_A, ENCODER_4_A };
static const encoder_channel2_enum ENC_B_PINS[4] = { ENCODER_1_B, ENCODER_2_B, ENCODER_3_B, ENCODER_4_B };

/*============================================================================
 * 公共函数实现
 *============================================================================*/

/**
 * @brief  初始化 PID 速度控制系统
 *
 * 初始化顺序:
 *   1. GPIO 方向引脚  → 4路, 推挽输出, 默认高电平 (正转方向)
 *   2. PWM 速度引脚   → 4路, 17kHz, 初始占空比 0%
 *   3. 正交编码器     → 4路, QTIMER 计数模式
 *   4. PIT 定时器     → 10ms 周期 (100Hz 控制频率)
 *   5. PID 状态初始化 → 清零积分、误差
 */
void pid_speed_control_init(void)
{
    uint8 i;

    /* ---- 1. 初始化电机引脚 ---- */
    for (i = 0; i < 4; i++)
    {
        /* GPIO 方向引脚: 推挽输出, 初始高电平 (正转) */
        gpio_init(MOTOR_DIR_PINS[i], GPO, GPIO_HIGH, GPO_PUSH_PULL);

        /* PWM 速度引脚: 17kHz, 初始占空比 0% (制动/停止) */
        pwm_init(MOTOR_PWM_PINS[i], PWM_FREQ, 0);
    }

    /* ---- 2. 初始化正交编码器 ---- */
    for (i = 0; i < 4; i++)
    {
        encoder_quad_init(ENCODER_IDX[i], ENC_A_PINS[i], ENC_B_PINS[i]);
    }

    /* ---- 3. 初始化 PIT 定时器 (10ms = 100Hz 控制频率) ---- */
    pit_ms_init(PIT_CH, PID_PERIOD_MS);

    /* ---- 4. 初始化 PID 控制器状态 ---- */
    for (i = 0; i < 4; i++)
    {
        motor[i].pid.Kp             = 0.0;   /* 默认比例增益 (保守初值) */
        motor[i].pid.Ki             = 0.0;   /* 默认积分增益 */
        motor[i].pid.Kd             = 0.0;   /* 默认微分增益 (关闭) */
        motor[i].pid.Kf             = 0.0;   /* 默认前馈增益 (target→duty 直通) */
        motor[i].pid.integral       = 0.0f;
        motor[i].pid.prev_speed     = 0.0f;
        motor[i].pid.output         = 0.0f;
        motor[i].pid.integral_limit = (float)MAX_DUTY_PERCENT;  /* 积分上限 = 占空比上限 */

        motor[i].target_speed       = 0;
        motor[i].active_target      = 0;
        motor[i].current_speed      = 0;
        motor[i].prev_encoder_count = 0;
        motor[i].duty_output        = 0;
        motor[i].enabled            = false;
    }
		
		// 给 电机1 (索引 0) 独立设置参数
		motor[0].pid.Kp = 0.02f;
		motor[0].pid.Ki = 0.002f;
		motor[0].pid.Kd = 0.02f;
		motor[0].pid.Kf = 0.05f; // 前馈: target→duty直通映射, 四路统一
		
		// 给 电机2 (索引 1) 独立设置参数
		motor[1].pid.Kp = 0.05f;
		motor[1].pid.Ki = 0.0015f;
		motor[1].pid.Kd = 0.0f;
		motor[1].pid.Kf = 0.05f;
		pid_speed_control_set_direction_invert(1, true); //编码器2方向翻转
		
		// 给 电机3 (索引 2) 独立设置参数
		motor[2].pid.Kp = 0.03f;
		motor[2].pid.Ki = 0.002f;
		motor[2].pid.Kd = 0.00f;
		motor[2].pid.Kf = 0.05f;
		
		// 给 电机4 (索引 3) 独立设置参数
		motor[3].pid.Kp = 0.03f;
		motor[3].pid.Ki = 0.002f;
		motor[3].pid.Kd = 0.0f;
		motor[3].pid.Kf = 0.05f;
		pid_speed_control_set_direction_invert(3, true); //编码器4方向翻转
		
    /* 全局 PID 默认关闭, 需用户调用后使能 */
    pid_enabled = false;
}

/**
 * @brief  PID 速度控制更新函数
 *
 * 由 PIT_CH0 中断服务函数 (isr.c) 周期调用, 默认每 10ms 执行一次。
 *
 * 执行流程:
 *   for 电机1~4:
 *     1. 读取编码器原始脉冲累计值 (不清零)
 *     2. 差分计算当前速度 = 本次 - 上次 (单位: 脉冲/PID周期)
 *     3. 若全局PID使能 → PID+前馈计算 → 更新电机输出
 *     4. 若全局PID禁止 → 电机输出置零 (制动)
 *
 * 注意事项:
 *   - 此函数在 ISR 上下文中执行, 必须快速返回
 *   - 不包含任何阻塞调用 (无 printf, 无 delay)
 *   - 编码器不清零, 使用差分方式, 避免读-清零之间的脉冲丢失
 */
void pid_speed_control_update(void)
{
    uint8 i;
    int16 duty;

    for (i = 0; i < 4; i++)
    {
        /* 步骤1: 读取编码器累计脉冲数 (不清零, 使用差分计算) */
        int16 raw_count = encoder_get_count(ENCODER_IDX[i]);

        /* 步骤2: 差分计算当前速度 = 本周期脉冲增量
           int16 自然溢出使差分在计数器溢出时仍能正确工作 */
        motor[i].current_speed = (int16)(raw_count - motor[i].prev_encoder_count);
        motor[i].prev_encoder_count = raw_count;

        /* 步骤3: 若编码器方向反转, 取反速度 (适配接线极性与电机转向不一致) */
        if (motor[i].direction_invert)
        {
            /* INT16_MIN 钳位: -(-32768) = +32768 溢出 int16, 钳位为 INT16_MAX */
            if (motor[i].current_speed == INT16_MIN)
            {
                motor[i].current_speed = INT16_MAX;
            }
            else
            {
                motor[i].current_speed = (int16)(-(int32)motor[i].current_speed);
            }
        }

        /* 注意: 不再调用 encoder_clear_count(), 避免读-清之间的脉冲丢失 */
    }

    /* 步骤3.5: 安全检查 — 任一电机速度超过 safety_limit × 最大目标值则紧急制动 */
    {
        int16 max_target = 0;
        int16 abs_speed;
        for (i = 0; i < 4; i++)
        {
            int16 tgt = motor[i].target_speed;
            if (tgt < 0) tgt = (int16)(-tgt);
            if (tgt > max_target) max_target = tgt;
        }
        if (max_target < 10) max_target = 40;  /* 最小保护阈值 (对应 AUTOTUNE_STEP_TARGET) */

        for (i = 0; i < 4; i++)
        {
            abs_speed = motor[i].current_speed;
            if (abs_speed < 0) abs_speed = (int16)(-abs_speed);
            if (abs_speed > max_target * 5)
            {
                /* 紧急制动全部电机 */
                for (uint8 j = 0; j < 4; j++)
                {
                    motor[j].duty_output = 0;
                    motor[j].pid.integral = 0.0f;
                    motor[j].pid.prev_speed = (float)motor[j].current_speed;
                    motor[j].active_target = 0;
                    motor_set_output(j, 0);
                }
                pid_enabled = false;
                return;  /* 跳过本轮 PID, 等待主循环处理 */
            }
        }
    }

    for (i = 0; i < 4; i++)
    {
        /* 步骤4: PID 控制 */
        if (pid_enabled && motor[i].enabled)
        {
            /* 步骤4.0: 参考输入整形 — 仅对"降速/反向"限制斜率, "升速"即时跟随。
               把突然的降速指令整形成匀减速斜坡, 让积分器有时间收敛到新稳态,
               从根本上消除位置式 PID 降速时的欠调(超调); 升速手感完全不受影响。 */
            motor[i].active_target = shape_decel_target(motor[i].active_target,
                                                        motor[i].target_speed);

            /* 执行 PID 计算 (跟踪整形后的 active_target, 而非原始 target_speed) */
            duty = pid_compute(&motor[i].pid,
                               motor[i].active_target,
                               motor[i].current_speed);

            motor[i].duty_output = duty;
            motor_set_output(i, duty);
        }
        else
        {
            /* PID 未使能 → 电机制动 (EN=0, 低侧 MOSFET 导通)
               注意: prev_speed 必须跟踪 current_speed, 而非清零!
               若电机在制动期间仍在滑行 (惯性/外力/下坡), 清零 prev_speed
               会导致下个 START 时 d_term = -Kd×(current_speed - 0) 产生
               巨大微分冲击 (Derivative Kick), 造成电机剧烈抖动甚至反冲。 */
            motor[i].duty_output = 0;
            motor[i].pid.integral = 0.0f;
            motor[i].pid.prev_speed = (float)motor[i].current_speed;
            motor[i].active_target = 0;   /* 制动: 整形目标归零, 重新使能后从 0 平滑升速 */
            motor_set_output(i, 0);
        }
    }
}

/**
 * @brief  设置 4 路电机目标速度
 *
 * @param  speed1~speed4  目标速度 (编码脉冲/控制周期)
 *         正数 = 电机正转 (前进)
 *         负数 = 电机反转 (后退)
 *         零   = 电机停止
 *
 * 速度单位换算示例:
 *   500线编码器, 10ms控制周期:
 *   target=100 → 100脉冲/10ms = 10000脉冲/秒
 *   RPM = 10000脉冲/秒 × 60秒 / 500线 = 1200 RPM
 */
void pid_speed_control_set_target(int16 speed1, int16 speed2,
                                   int16 speed3, int16 speed4)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();  /* 临界区: 防止 PIT ISR 读到半更新状态 */

    /* 目标突变时按比例缩放积分, 避免旧稳态积分阻碍新目标的刹车/加速 */
    int16 targets[4] = { speed1, speed2, speed3, speed4 };
    for (uint8 i = 0; i < 4; i++)
    {
        int16 old_target = motor[i].target_speed;
        motor[i].target_speed = targets[i];
			
        if (motor[i].pid.Ki > 0.0001f)
        {
            int16 old_abs = (old_target < 0) ? (int16)(-old_target) : old_target;
            int16 new_abs = (targets[i] < 0) ? (int16)(-targets[i]) : targets[i];

            if (old_target != 0 && targets[i] != 0
                && (old_target > 0) == (targets[i] > 0)
                && new_abs > old_abs)
            {
                /* 同向"加速"(幅值增大): 按比例放大积分, 快速建立更高的新稳态输出。
                   这一支完整保留原有优秀的升速表现 (active_target 同时即时跳到新目标)。 */
//                float scale = (float)targets[i] / (float)old_target;
//                motor[i].pid.integral *= scale;
            }
            else if (targets[i] == 0
                     || (old_target != 0 && (old_target > 0) != (targets[i] > 0)))
            {
                /* 停机或换向: 清零积分 */
                motor[i].pid.integral = 0.0f;
            }
            /* 同向"减速"(幅值减小)—— 关键修复: 不再按比例砍积分!
               原 integral*=scale 假设稳态占空比与速度成正比(过原点), 但电机有
               静摩擦/PWM死区偏置 (duty≈k·v+b), 按比例缩放会把积分砍得过低,
               而降速时输出不饱和、抗饱和不触发, 无人纠正 → 稳态驱动不足 → 降速超调。
               现改由 active_target 斜坡降速, 让积分随实测速度一起自然收敛到正确新稳态。
               (old_target==0 且 new!=0 → 积分本就≈0, 同样不动) */

            /* 钳位, 防止越界 */
            float clamp_val = motor[i].pid.integral_limit / motor[i].pid.Ki;
            if (motor[i].pid.integral >  clamp_val) motor[i].pid.integral =  clamp_val;
            if (motor[i].pid.integral < -clamp_val) motor[i].pid.integral = -clamp_val;
        }
    }

    __set_PRIMASK(primask);
}

/**
 * @brief  设置 PID 四个增益参数 (4路统一设置)
 *
 * 修改后自动:
 *   1. 更新全部 4 路电机的 Kp/Ki/Kd/Kf
 *   2. 按比例重算积分值 (Bumpless Transfer)
 *   3. 保留当前速度到 prev_speed (避免微分冲击)
 *
 * @param  Kp  比例增益 (P) — 响应当前误差
 * @param  Ki  积分增益 (I) — 消除稳态误差
 * @param  Kd  微分增益 (D) — 抑制超调/震荡
 * @param  Kf  前馈增益 (F) — 目标速度→占空比映射 (Kf=1.0 = 开环直通)
 */
void pid_speed_control_set_pid_params(float Kp, float Ki, float Kd, float Kf)
{
    uint8 i;
    uint32_t primask;

    /* 拒绝负参数: 负增益会使电机加速远离目标值 (正反馈), 极其危险 */
    if (Kp < 0.0f || Ki < 0.0f || Kd < 0.0f || Kf < 0.0f)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();  /* 临界区: 防止 PIT ISR 读到半更新的参数 */

    for (i = 0; i < 4; i++)
    {
        float old_Ki = motor[i].pid.Ki;

        motor[i].pid.Kp         = Kp;
        motor[i].pid.Ki         = Ki;
        motor[i].pid.Kd         = Kd;
        motor[i].pid.Kf         = Kf;

        /* 无扰切换 (Bumpless Transfer): 按新旧 Ki 比例重算 integral,
           使 i_term = Ki × integral 在参数切换瞬间保持不变, 避免积分器
           直接清零导致的输出断崖下跌和电机剧烈抖动。
           若新旧任一 Ki≈0, 则安全清零 (无法做比例还原) */
        if (old_Ki > 0.0001f && Ki > 0.0001f)
        {
            motor[i].pid.integral = motor[i].pid.integral * old_Ki / Ki;
        }
        else
        {
            motor[i].pid.integral = 0.0f;
        }

        motor[i].pid.prev_speed = (float)motor[i].current_speed;  /* 保留当前速度, 避免 D 项冲击 */
    }

    __set_PRIMASK(primask);
}

/**
 * @brief  设置单路编码器方向反转 (同步 encoder_distance 模块)
 *
 * 用途: 当编码器接线极性与电机实际转向不一致时 (正占空比→编码器负读数),
 *       设置 direction_invert=true 使 PID 控制的方向约定与物理方向一致。
 *
 * 同步: 同时更新 encoder_distance 模块的方向反转 (保持两个模块一致),
 *       确保 distance_mm 的符号与车辆实际运动方向匹配。
 *
 * @param  motor_index  电机索引 (0~3)
 * @param  invert       true=反转编码器读数方向
 */
void pid_speed_control_set_direction_invert(uint8 motor_index, bool invert)
{
    uint32 primask;

    if (motor_index >= 4)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();  /* 临界区: 防止 ISR 读到半更新状态 */

    motor[motor_index].direction_invert = invert;

    __set_PRIMASK(primask);

    /* 同步 encoder_distance 模块: 保持两个模块的方向约定一致 */
    encoder_distance_set_direction_invert(motor_index, invert);
}

/**
 * @brief  紧急制动单路电机 (在 ISR 中检测到编码器反转后立即调用)
 *
 * 执行顺序:
 *   1. 清零 PID 积分 + prev_speed (防止下次 PID 计算时的微分冲击)
 *   2. 设置目标速度 = 0
 *   3. 立即设置 PWM 占空比 = 0 (切断电机动力, 不等待下一个 ISR 周期)
 *
 * 注意: 此函数可在 ISR 上下文中调用 (被 pid_autotune_collect_sample 调用),
 *       不包含任何阻塞操作 (无 printf, 无 delay)。
 */
void pid_speed_control_brake_motor(uint8 motor_index)
{
    if (motor_index >= 4)
    {
        return;
    }

    /* 清零 PID 状态 */
    motor[motor_index].pid.integral   = 0.0f;
    motor[motor_index].pid.prev_speed = 0.0f;
    motor[motor_index].pid.output     = 0.0f;
    motor[motor_index].target_speed   = 0;
    motor[motor_index].active_target  = 0;
    motor[motor_index].duty_output    = 0;

    /* 立即切断 PWM (DIR 电平不重要, PWM=0 时电机不转) */
    pwm_set_duty(MOTOR_PWM_PINS[motor_index], 0);
}

/*============================================================================
 * 静态函数实现
 *============================================================================*/

/**
 * @brief  设置单个电机的方向与速度
 *
 * DRV8701E PH/EN 控制逻辑:
 *   duty > 0  → PH=HIGH (正转), EN=PWM占空比=duty%
 *   duty < 0  → PH=LOW  (反转), EN=PWM占空比=|duty|%
 *   duty = 0  → EN=0 (制动, 低侧MOSFET导通)
 *
 * 安全限制:
 *   |duty| 被钳位在 [0, MAX_DUTY_PERCENT] 范围内
 *
 * @param  motor_index  电机索引 (0~3)
 * @param  duty         占空比 (-100 ~ +100)
 */
static void motor_set_output(uint8 motor_index, int16 duty)
{
    uint32 pwm_duty;

    /* 边界检查: 确保 motor_index 在有效范围内 */
    if (motor_index >= 4)
    {
        return;
    }

    /* 钳位占空比到安全范围 */
    if (duty > MAX_DUTY_PERCENT)
    {
        duty = MAX_DUTY_PERCENT;
    }
    else if (duty < -MAX_DUTY_PERCENT)
    {
        duty = -MAX_DUTY_PERCENT;
    }
		
		/* =================== 明确新增以下代码 =================== */
    /* 物理方向转换：如果是电机 3 (索引2) 或电机 4 (索引3)，将底层占空比取反 */
    if (motor_index == 2 || motor_index == 3)
    {
        duty = -duty;
    }
    /* ======================================================= */

    /* 最小占空比强制: |duty|>0 时至少输出 MIN_DUTY_PERCENT，克服静摩擦死区 */
    if (duty > 0 && duty < MIN_DUTY_PERCENT)
    {
        duty = MIN_DUTY_PERCENT;
    }
    else if (duty < 0 && duty > -MIN_DUTY_PERCENT)
    {
        duty = -MIN_DUTY_PERCENT;
    }

    if (duty > 0)
    {
        /* 正转: DIR=HIGH, EN=占空比 */
        gpio_set_level(MOTOR_DIR_PINS[motor_index], GPIO_HIGH);
        pwm_duty = ((uint32)duty * (uint32)PWM_DUTY_MAX) / 100;
        pwm_set_duty(MOTOR_PWM_PINS[motor_index], pwm_duty);
    }
    else if (duty < 0)
    {
        /* 反转: DIR=LOW, EN=|占空比| */
        gpio_set_level(MOTOR_DIR_PINS[motor_index], GPIO_LOW);
        pwm_duty = ((uint32)(-duty) * (uint32)PWM_DUTY_MAX) / 100;
        pwm_set_duty(MOTOR_PWM_PINS[motor_index], pwm_duty);
    }
    else
    {
        /* 制动: EN=0 (不关心 DIR 电平) */
        pwm_set_duty(MOTOR_PWM_PINS[motor_index], 0);
    }
}

/**
 * @brief  参考输入整形: 仅对"降速/反向"限速, "升速"即时跟随 (实现)
 *
 * 用 int32 中间量做加减, 避免接近 INT16 边界时的溢出 (实际目标幅值远小于此)。
 */
static int16 shape_decel_target(int16 active, int16 command)
{
    int32 a = active;
    int32 c = command;
    int32 abs_a = (a < 0) ? -a : a;
    int32 abs_c = (c < 0) ? -c : c;

    /* 同向 (含 0) 且幅值不减小 → 升速/保持: 即时跟随, 不改变升速手感 */
    bool same_sign = ((a >= 0) && (c >= 0)) || ((a <= 0) && (c <= 0));
    if (same_sign && abs_c >= abs_a)
    {
        return command;
    }

    /* 其余 (同向降速 / 反向跨零): 每周期最多朝 command 移动 TARGET_DECEL_STEP,
       且不越过 command。反向时先匀减速到 0, 越过 0 后由上面的分支即时反向加速。 */
    if (a > c)
    {
        a -= TARGET_DECEL_STEP;
        if (a < c) { a = c; }
    }
    else
    {
        a += TARGET_DECEL_STEP;
        if (a > c) { a = c; }
    }
    return (int16)a;
}

/**
 * @brief  对单个电机执行一次位置式 PID + 前馈计算
 *
 * 算法:
 *   error     = target_speed - current_speed
 *   P_term    = Kp × error
 *   integral += error                     (累加, 无单独钳位)
 *   I_term    = Ki × integral
 *   D_term    = -Kd × (current_speed - prev_speed)   (微分先行)
 *   FF_term   = Kf × target_speed                   (前馈)
 *   output    = P_term + I_term + D_term + FF_term
 *
 * 抗饱和措施 (两层防护):
 *   1. 输出限幅 + 回算 (Tracking Anti-Windup): 总输出超限时钳位输出,
 *      并回算修正积分器. 回算在总输出层面进行, 不单独限制 I 项,
 *      因此 P/D/FF 反向贡献可自然抵消部分 I 项, 不会产生人为静差.
 *      回算公式 integral -= (output - limit)/Ki 直接解出使 output=limit
 *      的积分平衡点, 无论入参 integral 为何值都收敛到同一结果,
 *      因此无需前置条件积分 — 单靠回算已完整覆盖所有饱和场景.
 *   2. 当 Ki=0 时积分项禁用
 *
 * 微分先行说明:
 *   基于测量值变化率而非误差变化率计算微分，避免目标速度突变
 *   时的微分冲击 (derivative kick)。
 *
 * @param  pid           PID 控制器指针
 * @param  target_speed  目标速度
 * @param  current_speed 当前速度
 * @return int16         PID 输出占空比 (-100 ~ +100)
 */
static int16 pid_compute(volatile pid_controller_t *pid, int16 target_speed, int16 current_speed)
{
    float error;
    float p_term, i_term, d_term;
    float output;

    /* ---- 计算误差 ---- */
    error = (float)(target_speed - current_speed);

    /* ---- 比例项 ---- */
    p_term = pid->Kp * error;

    /* ---- 微分项 (微分先行: 基于测量值变化率, 而非误差变化率) ---- */
    if (pid->Kd > 0.0001f)
    {
        /* 微分先行: D = -Kd × (当前速度 - 上次速度)
           避免目标速度突变时的微分冲击 (derivative kick) */
        d_term = -pid->Kd * ((float)current_speed - pid->prev_speed);
    }
    else
    {
        /* Kd=0 时禁用微分项 */
        d_term = 0.0f;
    }

    /* ---- 积分项 ---- */
    if (pid->Ki > 0.0001f)
    {
        /* 积分分离: 大误差时冻结积分, 避免瞬态耗尽或灌爆积分器。
           set_target() 已按目标比例缩放积分至新稳态偏置, 此处仅在小误差时微调 */
        float abs_error = (error > 0.0f) ? error : -error;
        if (abs_error < (float)INTEGRAL_SEPARATION_THRESHOLD)
        {
            pid->integral += error;
        }

        /* 积分钳位: 限制 I_term 贡献在 ±integral_limit 范围内, 从源头防饱和 */
        float integral_clamp = pid->integral_limit / pid->Ki;
        if (pid->integral >  integral_clamp) pid->integral =  integral_clamp;
        if (pid->integral < -integral_clamp) pid->integral = -integral_clamp;

        i_term = pid->Ki * pid->integral;
    }
    else
    {
        /* Ki=0 时禁用积分项 */
        i_term = 0.0f;
        pid->integral = 0.0f;
    }

    /* 保存本次速度供下次微分计算 */
    pid->prev_speed = (float)current_speed;

    /* ---- 合成输出 (含前馈) ---- */
    output = p_term + i_term + d_term + pid->Kf * (float)target_speed;

    /* ---- 输出限幅 + 回算 (Tracking Anti-Windup) ----
       当总输出超出限制时, 钳位输出并回算修正积分器。
       回算公式: integral -= (output - limit) / Ki
       展开: integral_final = (limit - P - D - FF) / Ki
       旧的 integral 值完全消掉 — 无论 integral 从何值起步,
       回算都将其强制收敛到使 output=limit 的唯一平衡点,
       单靠此机制已完整覆盖所有饱和场景 (预防+治疗一体)。

       回算发生在总输出层面而非 I 项层面, P/D/FF 项的反向
       贡献自然被纳入考量, 不会错误阉割 I 项的合法出力。

       例: P+D+FF=-50, integral=60, Ki=2.0, limit=100
           i_term=120, output=-50+120=70 → 不触发钳位, 输出 70% ✓
           (旧逻辑会先把 i_term 砍到 100, 再算 output=-50+100=50, 损失 20%) */
    /* 抗饱和: 仅当积分项"有罪"(推往饱和方向) 且 分离未冻结(小误差) 时才回算。
       大误差时分离已保护积分, 抗饱和只钳位输出, 不连坐积分器 */
    if (output > pid->integral_limit)
    {
        if (pid->Ki > 0.0001f && i_term > 0.0f)
        {
            float abs_err = (error > 0.0f) ? error : -error;
            if (abs_err < (float)INTEGRAL_SEPARATION_THRESHOLD)
            {
                float excess = output - pid->integral_limit;
                pid->integral -= excess / pid->Ki;
            }
        }
        output = pid->integral_limit;
    }
    else if (output < -pid->integral_limit)
    {
        if (pid->Ki > 0.0001f && i_term < 0.0f)
        {
            float abs_err = (error > 0.0f) ? error : -error;
            if (abs_err < (float)INTEGRAL_SEPARATION_THRESHOLD)
            {
                float excess = output - (-pid->integral_limit);
                pid->integral -= excess / pid->Ki;
            }
        }
        output = -pid->integral_limit;
    }

    pid->output = output;

    return (int16)output;
}

/**
 * @brief  设置单个电机的 PID 增益参数
 *
 * @param  motor_index 电机索引 (0~3)
 * @param  Kp  比例增益
 * @param  Ki  积分增益
 * @param  Kd  微分增益
 * @param  Kf  前馈增益
 */
void pid_speed_control_set_single_pid_params(uint8 motor_index, float Kp, float Ki, float Kd, float Kf)
{
    uint32_t primask;
    float old_Ki;

    /* 参数合法性及索引边界检查 */
    if (motor_index >= 4 || Kp < 0.0f || Ki < 0.0f || Kd < 0.0f || Kf < 0.0f)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();  /* 临界区: 防止 PIT ISR 读到半更新的参数 */

    old_Ki = motor[motor_index].pid.Ki;

    motor[motor_index].pid.Kp = Kp;
    motor[motor_index].pid.Ki = Ki;
    motor[motor_index].pid.Kd = Kd;
    motor[motor_index].pid.Kf = Kf;

    /* 无扰切换 (Bumpless Transfer) */
    if (old_Ki > 0.0001f && Ki > 0.0001f)
    {
        motor[motor_index].pid.integral = motor[motor_index].pid.integral * old_Ki / Ki;
    }
    else
    {
        motor[motor_index].pid.integral = 0.0f;
    }

    /* 保留当前速度, 避免 D 项冲击 */
    motor[motor_index].pid.prev_speed = (float)motor[motor_index].current_speed; 

    __set_PRIMASK(primask);
}


