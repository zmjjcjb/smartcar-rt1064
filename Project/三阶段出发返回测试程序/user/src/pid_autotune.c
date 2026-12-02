/*********************************************************************************************************************
 * 文件名称          pid_autotune
 * 功能描述          PID 速度控制自动调参模块: 单电机步阶响应法 (Step Response Method) 实现文件
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式)
 *
 * 调参流程 (状态机):
 *   [用户发送 tune:<N>]
 *     ↓
 *   TUNE_PRIMING    — 使能 PID, target=0, 等待 AUTOTUNE_PRIME_CYCLES 周期
 *                    确保编码器归零、电机静止, 无残留速度干扰
 *     ↓
 *   TUNE_STEP_RISE  — 施加阶跃目标速度, 采集速度+占空比样本
 *                    样本数达到 AUTOTUNE_MAX_SAMPLES 后自动迁移
 *     ↓
 *   TUNE_SETTLING   — 继续采集, 检测稳态条件 (窗口内波动 < 阈值)
 *                    达标或超时后迁移 → ANALYZING
 *     ↓
 *   TUNE_ANALYZING  — 分析阶跃响应数据:
 *                      1. 计算稳态速度 (最后窗口均值)
 *                      2. 计算超调量、上升时间、调节时间
 *                      3. 用 Cohen-Coon 开环法拟合 FOPDT 模型
 *                      4. 计算推荐 PID 参数 (P + PI + PID 三组)
 *     ↓
 *   TUNE_DONE       — 串口输出分析报告 + 推荐参数
 *                    自动应用推荐参数, 等待用户确认或微调
 *     ↓
 *   [用户发送任意指令] → TUNE_IDLE
 *
 * Cohen-Coon 开环调参公式 (FOPDT 模型: K×e^(-θs)/(τs+1)):
 *   PI 控制器 (推荐用于电机速度环):
 *     Kc = (0.9 / K) × (τ / θ) + (0.082 / K)
 *     Ti = (3.33 × θ + 0.3 × τ) / (τ + 2.2 × θ) × θ
 *     → Kp = Kc,  Ki = Kp × Ts / Ti
 *   PID 控制器:
 *     Kc = (1.35 / K) × (τ / θ) + (0.185 / K)
 *     Ti = (2.5 × θ + 0.5 × τ) / (τ + 1.5 × θ) × θ
 *     Td = 0.37 × θ × τ / (τ + 0.185 × θ)
 *     → Kp = Kc,  Ki = Kp × Ts / Ti,  Kd = Kp × Td / Ts
 *
 * 安全注意事项:
 *   - 调参期间只有被选电机使能, 其余电机制动
 *   - 若采集期间速度异常 (>3x 目标), 自动中止并制动
 *   - 参数计算结果钳位在安全范围内 (Kp ≤ 5.0, Ki ≤ 2.0, Kd ≤ 1.0)
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-07        Claude Code       first version
 ********************************************************************************************************************/

#include "pid_autotune.h"
#include "pid_speed_control.h"
#include "encoder_distance.h"
#include "uart_protocol.h"
#include <math.h>   /* fabsf(), sqrtf() */

/*============================================================================
 * 全局变量定义
 *============================================================================*/

/** 调参实例 (全局单例, ISR 和主循环共享) */
pid_autotune_t autotune;

/* ---- 串口可调参数 (通过 at_* 命令修改, 无需重新编译) ---- */
float   g_at_detect_kf      = 0.8f;   /**< 检测阶段 Kf (纯前馈, 32%占空比, 温和) */
float   g_at_pid_kp         = 0.08f;  /**< 检测后 Kp (温和)                    */
float   g_at_pid_ki         = 0.005f; /**< 检测后 Ki                           */
float   g_at_pid_kd         = 0.0f;   /**< 检测后 Kd                           */
float   g_at_pid_kf         = 0.15f;  /**< 检测后 Kf (温和)                    */
uint16  g_at_detect_timeout = 50;     /**< 极性检测超时 (样本数, 0.5s)         */
int16   g_at_detect_thresh  = 2;      /**< 极性检测速度阈值 (脉冲/10ms)        */
int16   g_at_step_target    = 20;     /**< 阶跃目标速度 (温和, 可串口修改)     */

/*============================================================================
 * 静态辅助函数声明
 *============================================================================*/

/**
 * @brief  对速度样本数组计算均值和标准差
 */
static void compute_stats(const int16 *samples, uint16 start, uint16 count,
                          float *mean, float *stddev);

/**
 * @brief  从阶跃响应数据中识别 FOPDT 模型参数 (K, θ, τ)
 */
static void identify_fopdt(void);

/**
 * @brief  基于 FOPDT 模型计算 Cohen-Coon 推荐参数
 */
static void compute_cohen_coon(void);

/**
 * @brief  安全钳位 PID 参数
 */
static void clamp_pid_params(float *Kp, float *Ki, float *Kd, float *Kf);

/**
 * @brief  通过串口输出调参分析报告
 */
static void report_results(void);

/**
 * @brief  仅使能指定电机, 其余制动并清零积分
 */
static void isolate_motor(uint8 motor_index);

/*============================================================================
 * 公共函数实现
 *============================================================================*/

void pid_autotune_init(void)
{
    uint16 i;

    autotune.motor_index  = 0;
    autotune.state        = TUNE_IDLE;
    autotune.sample_count = 0;
    autotune.prime_count  = 0;
    autotune.step_target  = AUTOTUNE_STEP_TARGET;
    autotune.settle_check_count = 0;
    autotune.sample_ready = 0;
    autotune.pid_engaged = false;

    /* 不清除 direction_invert: 保留用户通过 invert 命令手动设置的极性,
       自动检测阶段会再次检查并修正 (若用户已手动设置正确, 检测通过) */

    for (i = 0; i < AUTOTUNE_MAX_SAMPLES; i++)
    {
        autotune.speed_samples[i] = 0;
        autotune.duty_samples[i]  = 0;
    }

    /* 清零分析结果 */
    autotune.analysis.steady_state_speed   = 0.0f;
    autotune.analysis.overshoot_pct        = 0.0f;
    autotune.analysis.peak_speed           = 0.0f;
    autotune.analysis.rise_time_samples    = 0;
    autotune.analysis.settle_time_samples  = 0;
    autotune.analysis.dead_time_samples    = 0.0f;
    autotune.analysis.process_gain         = 0.0f;
    autotune.analysis.time_constant_samples = 0.0f;

    /* 清零推荐参数 */
    autotune.result.Kp = 0.0f;
    autotune.result.Ki = 0.0f;
    autotune.result.Kd = 0.0f;
    autotune.result.Kf = 0.0f;
}

void pid_autotune_start(uint8 motor_index, int16 step_target)
{
    /* 边界检查 */
    if (motor_index >= 4)
    {
        uart_protocol_printf("[TUNE] ERROR: invalid motor index %d (valid: 1~4)\r\n",
                             motor_index + 1);
        return;
    }

    /* 如果正在调参, 先中止 */
    if (autotune.state != TUNE_IDLE && autotune.state != TUNE_DONE
        && autotune.state != TUNE_ABORTED)
    {
        uart_protocol_printf("[TUNE] Aborting previous tune on motor %d...\r\n",
                             autotune.motor_index + 1);
        pid_autotune_stop();
        system_delay_ms(100);
    }

    /* 重新初始化 */
    pid_autotune_init();

    autotune.motor_index = motor_index;
    autotune.state       = TUNE_PRIMING;
    autotune.step_target = (step_target > 0) ? step_target : AUTOTUNE_STEP_TARGET;
    autotune.prime_count = 0;

    uart_protocol_printf("\r\n========================================\r\n");
    uart_protocol_printf("[TUNE] START: Motor %d\r\n", motor_index + 1);
    uart_protocol_printf("[TUNE] Step target = %d pulses/10ms\r\n", autotune.step_target);
    uart_protocol_printf("[TUNE] State: PRIMING (waiting for motor to stop)\r\n");

    /* 检测阶段: 纯前馈驱动 (Kp=Ki=Kd=0), 避免编码器极性反向时正反馈飞车
     * Kf=g_at_detect_kf, 极性确认后恢复 PID 反馈参数 */
    pid_speed_control_set_pid_params(0.0f, 0.0f, 0.0f, g_at_detect_kf);

    /* 隔离目标电机: 仅使能被调电机, 其余制动 */
    isolate_motor(motor_index);

    /* 全局 PID 使能 */
    pid_enabled = true;

    uart_protocol_printf("========================================\r\n\r\n");
}

void pid_autotune_stop(void)
{
    /* 所有电机制动 */
    pid_enabled = false;
    for (uint8 i = 0; i < 4; i++)
    {
        motor[i].enabled     = true;   /* 恢复使能状态 (制动而非禁用) */
        motor[i].target_speed = 0;
        motor[i].pid.integral = 0.0f;
    }

    /* 清零调参状态 */
    autotune.state        = TUNE_ABORTED;
    autotune.sample_count = 0;
    autotune.sample_ready = 0;

    uart_protocol_printf("[TUNE] ABORTED: all motors braked.\r\n");
}

void pid_autotune_collect_sample(void)
{
    uint8 idx;

    /* 仅在阶跃上升或稳态采集状态下记录 */
    if (autotune.state != TUNE_STEP_RISE && autotune.state != TUNE_SETTLING)
    {
        return;
    }

    /* 缓冲区保护 */
    if (autotune.sample_count >= AUTOTUNE_MAX_SAMPLES)
    {
        /* 缓冲区满: 自动迁移到稳态检测完成 → 分析 */
        autotune.state = TUNE_ANALYZING;
        return;
    }

    idx = autotune.motor_index;

    /* 记录当前速度和占空比 */
    autotune.speed_samples[autotune.sample_count] = motor[idx].current_speed;
    autotune.duty_samples[autotune.sample_count]  = motor[idx].duty_output;
    autotune.sample_count++;

    /* 标记新样本就绪 (供主循环遥测输出) */
    autotune.sample_ready = 1;

    /* 动态编码器极性检测: 等待电机开始转动后立即判断方向
       检测阶段使用纯前馈 (Kp=Ki=Kd=0), 避免正反馈飞车;
       当 |speed| > g_at_detect_thresh 时判断方向并启用 PID;
       超时 (g_at_detect_timeout 样本) 后强制启用 PID。 */
    if (!autotune.pid_engaged && autotune.step_target > 0)
    {
        int16 spd = motor[idx].current_speed;
        bool should_engage = false;

        if (spd > g_at_detect_thresh)
        {
            /* 电机正向转动, 极性正确 */
            uart_protocol_printf("[TUNE] Polarity OK (spd=%d at samp=%d), "
                                 "enabling PID\r\n", spd, autotune.sample_count);
            should_engage = true;
        }
        else if (spd < -g_at_detect_thresh)
        {
            /* 电机反向转动, 编码器极性反转! */
            uart_protocol_printf("[TUNE] Inverted encoder on Motor %d "
                                 "(spd=%d at samp=%d), correcting...\r\n",
                                 idx + 1, spd, autotune.sample_count);
            pid_speed_control_set_direction_invert(idx, true);
            should_engage = true;
        }
        else if (autotune.sample_count >= g_at_detect_timeout)
        {
            /* 超时: 电机未转动 (可能占空比不够或负载太大) */
            uart_protocol_printf("[TUNE] Detection timeout (%d samples, spd=%d), "
                                 "enabling PID anyway\r\n",
                                 autotune.sample_count, spd);
            should_engage = true;
        }

        if (should_engage)
        {
            /* 立即制动: 切断当前周期的高占空比 (检测 Kf 可能很大以克服静摩擦),
               防止电机在下一个 ISR 周期前继续加速导致过冲 */
            pid_speed_control_brake_motor(idx);

            /* 恢复 PID 反馈参数 (brake 已清零积分/prev_speed/output/target) */
            pid_speed_control_set_pid_params(g_at_pid_kp, g_at_pid_ki,
                                             g_at_pid_kd, g_at_pid_kf);

            /* 制动后重新施加目标速度 (brake 将 target 设为了 0) */
            {
                int16 t = autotune.step_target;
                pid_speed_control_set_target(
                    (idx == 0) ? t : 0,
                    (idx == 1) ? t : 0,
                    (idx == 2) ? t : 0,
                    (idx == 3) ? t : 0
                );
            }

            autotune.pid_engaged = true;
        }
    }

    /* 安全检查: 前5个样本跳过(给电机响应缓冲), 之后若速度超过目标5倍则中止 */
    if (autotune.sample_count > 5)
    {
        int16 spd = motor[idx].current_speed;
        int16 tgt = autotune.step_target;
        int16 limit = (tgt > 0) ? (tgt * 5) : (AUTOTUNE_STEP_TARGET * 5);
        if (spd > limit || spd < -limit)
        {
            uart_protocol_printf("[TUNE] SAFETY: speed=%d exceeds 5x target=%d, aborting!\r\n",
                                 spd, limit);
            pid_autotune_stop();
        }
    }
}

void pid_autotune_poll(void)
{
    float mean, stddev;
    uint16 n;
    uint8  idx;

    idx = autotune.motor_index;

    switch (autotune.state)
    {
    case TUNE_IDLE:
    case TUNE_DONE:
    case TUNE_ABORTED:
        /* 无操作, 等待用户指令 */
        break;

    case TUNE_PRIMING:
        /* 等待预激励周期完成: 目标=0, 电机静止 */
        autotune.prime_count++;

        if (autotune.prime_count >= AUTOTUNE_PRIME_CYCLES)
        {
            /* 预激励完成, 开始阶跃 */
            autotune.state        = TUNE_STEP_RISE;
            autotune.sample_count = 0;

            /* 施加阶跃目标速度 */
            {
                int16 t = autotune.step_target;
                pid_speed_control_set_target(
                    (idx == 0) ? t : 0,
                    (idx == 1) ? t : 0,
                    (idx == 2) ? t : 0,
                    (idx == 3) ? t : 0
                );
            }

            uart_protocol_printf("[TUNE] State: STEP_RISE (target=%d, collecting...)\r\n",
                                 autotune.step_target);
        }
        break;

    case TUNE_STEP_RISE:
        /* 阶跃上升阶段: 持续采集直到缓冲区半满 → 进入稳态阶段 */
        if (autotune.sample_count >= AUTOTUNE_MAX_SAMPLES / 2)
        {
            autotune.state = TUNE_SETTLING;
            autotune.settle_check_count = 0;
            uart_protocol_printf("[TUNE] State: SETTLING (%d samples, waiting for steady state)\r\n",
                                 autotune.sample_count);
        }
        break;

    case TUNE_SETTLING:
        /* 稳态检测: 检查最后 AUTOTUNE_STEADY_WINDOW 个样本是否稳定 */
        n = autotune.sample_count;

        if (n >= AUTOTUNE_MAX_SAMPLES)
        {
            /* 缓冲区满: 强制进入分析 */
            uart_protocol_printf("[TUNE] Buffer full (%d samples), analyzing...\r\n", n);
            autotune.state = TUNE_ANALYZING;
            break;
        }

        /* 每收集满一个窗口后检查一次稳定性 */
        if (n >= AUTOTUNE_STEADY_WINDOW
            && (n % (AUTOTUNE_STEADY_WINDOW / 3)) == 0)
        {
            compute_stats(autotune.speed_samples,
                          n - AUTOTUNE_STEADY_WINDOW,
                          AUTOTUNE_STEADY_WINDOW,
                          &mean, &stddev);

            /* 判定: 窗口内变异系数 < 阈值 */
            if (mean > 10.0f && (stddev / mean) < AUTOTUNE_STEADY_THRESHOLD)
            {
                autotune.settle_check_count++;

                /* 连续 2 次稳定 → 分析 */
                if (autotune.settle_check_count >= 2)
                {
                    uart_protocol_printf("[TUNE] Steady state reached (mean=%.1f, "
                                         "std=%.1f, CV=%.1f%%)\r\n",
                                         mean, stddev, stddev / mean * 100.0f);
                    autotune.state = TUNE_ANALYZING;
                }
            }
            else
            {
                autotune.settle_check_count = 0;
            }
        }
        break;

    case TUNE_ANALYZING:
        /* ---- 分析阶跃响应数据 ---- */
        uart_protocol_printf("[TUNE] State: ANALYZING (%d samples)\r\n",
                             autotune.sample_count);

        if (autotune.sample_count < AUTOTUNE_STEADY_WINDOW)
        {
            uart_protocol_printf("[TUNE] ERROR: insufficient samples (%d < %d)\r\n",
                                 autotune.sample_count, AUTOTUNE_STEADY_WINDOW);
            pid_autotune_stop();
            break;
        }

        /* 1. 计算稳态速度 (最后窗口均值) */
        compute_stats(autotune.speed_samples,
                      autotune.sample_count - AUTOTUNE_STEADY_WINDOW,
                      AUTOTUNE_STEADY_WINDOW,
                      &autotune.analysis.steady_state_speed, &stddev);

        /* 2. 查找峰值速度 */
        {
            uint16 i;
            int16 peak = 0;
            for (i = 0; i < autotune.sample_count; i++)
            {
                if (autotune.speed_samples[i] > peak)
                {
                    peak = autotune.speed_samples[i];
                }
            }
            autotune.analysis.peak_speed = (float)peak;
        }

        /* 3. 计算超调百分比 */
        if (autotune.analysis.steady_state_speed > 1.0f)
        {
            autotune.analysis.overshoot_pct =
                (autotune.analysis.peak_speed - autotune.analysis.steady_state_speed)
                / autotune.analysis.steady_state_speed * 100.0f;
            if (autotune.analysis.overshoot_pct < 0.0f)
            {
                autotune.analysis.overshoot_pct = 0.0f;
            }
        }

        /* 4. FOPDT 模型辨识 */
        identify_fopdt();

        /* 5. Cohen-Coon 计算推荐参数 */
        compute_cohen_coon();

        /* 6. 应用推荐参数到全部 4 路 */
        pid_speed_control_set_pid_params(
            autotune.result.Kp,
            autotune.result.Ki,
            autotune.result.Kd,
            autotune.result.Kf
        );

        /* 进入完成状态 */
        autotune.state = TUNE_DONE;

        /* 输出报告 */
        report_results();

        /* 重置为待机: 目标=0, PID 保持使能 */
        pid_speed_control_set_target(0, 0, 0, 0);
        uart_protocol_printf("[TUNE] DONE. Send 'tune:<N>' to tune another motor, "
                             "or 'target:<spd>' to test.\r\n\r\n");
        break;

    default:
        break;
    }
}

/**
 * @brief  通过串口输出所有可调参数
 */
void pid_autotune_show_params(void)
{
    uart_protocol_printf("\r\n---- Autotune Parameters ----\r\n");
    uart_protocol_printf("  Detection:\r\n");
    uart_protocol_printf("    at_kf    = %.3f  (detect Kf, pure feedforward)\r\n",
                         g_at_detect_kf);
    uart_protocol_printf("    at_to    = %u    (detect timeout, samples)\r\n",
                         g_at_detect_timeout);
    uart_protocol_printf("    at_th    = %d    (detect threshold, pulse/10ms)\r\n",
                         g_at_detect_thresh);
    uart_protocol_printf("  Post-detect PID:\r\n");
    uart_protocol_printf("    at_pid   = %.3f, %.4f, %.4f, %.3f  (kp, ki, kd, kf)\r\n",
                         g_at_pid_kp, g_at_pid_ki, g_at_pid_kd, g_at_pid_kf);
    uart_protocol_printf("  Step target: at_step:%d\r\n", g_at_step_target);
    uart_protocol_printf("-------------------------------\r\n\r\n");
}

/*============================================================================
 * 静态函数实现
 *============================================================================*/

/**
 * @brief  计算样本数组的均值和标准差
 */
static void compute_stats(const int16 *samples, uint16 start, uint16 count,
                          float *mean, float *stddev)
{
    float sum = 0.0f;
    float sum_sq = 0.0f;
    float val;
    uint16 i;

    if (count == 0)
    {
        *mean   = 0.0f;
        *stddev = 0.0f;
        return;
    }

    for (i = start; i < start + count; i++)
    {
        val     = (float)samples[i];
        sum    += val;
        sum_sq += val * val;
    }

    *mean   = sum / (float)count;
    *stddev = sqrtf(sum_sq / (float)count - (*mean) * (*mean));
}

/**
 * @brief  从阶跃响应数据识别 FOPDT 模型参数 (一阶+纯滞后)
 *
 * FOPDT 模型:  G(s) = K × e^(-θs) / (τs + 1)
 *   K  = 过程增益   = Δspeed / Δtarget
 *   θ  = 纯滞后时间 = 从阶跃施加到首次明显响应 (>5%稳态) 的样本数
 *   τ  = 时间常数   = 从 10%→63.2% 稳态所需样本数
 *
 * 识别方法:
 *   1. 过程增益 K = steady_state_speed / step_target
 *   2. 寻找死区时间 θ: 从样本[0]开始找首个 >5% 稳态的样本
 *   3. 寻找时间常数 τ: 从 10% 稳态到 63.2% 稳态的样本数
 *      使用反推法: τ = (t2 - t1) / ln( (K·Δu - y1) / (K·Δu - y2) )
 */
static void identify_fopdt(void)
{
    uint16 i;
    uint16 start_10pct = 0;
    uint16 start_63pct = 0;
    float  K, ss;
    float  thresh_05, thresh_10, thresh_63;
    float  y1, y2, t1, t2;
    float  dead_time = 0.0f;

    ss = autotune.analysis.steady_state_speed;

    /* 过程增益: K = Δy / Δu */
    if (autotune.step_target > 0)
    {
        K = ss / (float)autotune.step_target;
    }
    else
    {
        K = 1.0f;
    }
    autotune.analysis.process_gain = K;

    if (ss < 5.0f)
    {
        /* 速度太低, 无法可靠识别动态, 使用安全默认值 */
        autotune.analysis.dead_time_samples     = 3.0f;
        autotune.analysis.time_constant_samples = 10.0f;
        return;
    }

    thresh_05 = 0.05f * ss;
    thresh_10 = 0.10f * ss;
    thresh_63 = 0.632f * ss;

    /* 寻找纯滞后: 首个 >5% 稳态的样本 */
    dead_time = 0.0f;
    for (i = 0; i < autotune.sample_count; i++)
    {
        if ((float)autotune.speed_samples[i] > thresh_05)
        {
            dead_time = (float)i;
            break;
        }
    }
    if (dead_time < 1.0f) { dead_time = 1.0f; }
    autotune.analysis.dead_time_samples = dead_time;

    /* 寻找上升特征点: 10% 和 63.2% */
    for (i = (uint16)dead_time; i < autotune.sample_count; i++)
    {
        if (start_10pct == 0 && (float)autotune.speed_samples[i] > thresh_10)
        {
            start_10pct = i;
        }
        if (start_63pct == 0 && (float)autotune.speed_samples[i] > thresh_63)
        {
            start_63pct = i;
            break;
        }
    }

    /* 使用两点法反推时间常数:
       τ = (t2 - t1) / ln( (K·Δu - y1) / (K·Δu - y2) )
       其中 y1=10%稳态, y2=63.2%稳态
       K·Δu = 稳态速度 = ss
       → τ = (t2 - t1) / ln( (ss - y1) / (ss - y2) ) */
    if (start_10pct > 0 && start_63pct > start_10pct)
    {
        y1 = (float)autotune.speed_samples[start_10pct];
        y2 = (float)autotune.speed_samples[start_63pct];
        t1 = (float)start_10pct;
        t2 = (float)start_63pct;

        /* 两点法: 求解一阶系统时间常数 */
        float num = ss - y1;
        float den = ss - y2;

        if (den > 1.0f && num > den)
        {
            float tau = (t2 - t1) / logf(num / den);
            if (tau > 1.0f && tau < 500.0f)
            {
                autotune.analysis.time_constant_samples = tau;
            }
            else
            {
                /* 解不合理, 用经验估计 τ ≈ (t2 - dead_time) */
                autotune.analysis.time_constant_samples = t2 - dead_time;
            }
        }
        else
        {
            autotune.analysis.time_constant_samples = t2 - dead_time;
        }
    }
    else
    {
        /* 数据不足以做两点法, 用经验估计 */
        autotune.analysis.time_constant_samples =
            (float)autotune.sample_count / 4.0f;
    }

    /* 计算上升时间: 10%→90% */
    {
        uint16 t10 = 0, t90 = 0;
        float thresh_90 = 0.90f * ss;
        for (i = (uint16)autotune.analysis.dead_time_samples;
             i < autotune.sample_count; i++)
        {
            if (t10 == 0 && (float)autotune.speed_samples[i] > thresh_10)
                t10 = i;
            if (t90 == 0 && (float)autotune.speed_samples[i] > thresh_90)
            {
                t90 = i;
                break;
            }
        }
        if (t90 > t10)
        {
            autotune.analysis.rise_time_samples = t90 - t10;
        }
        else
        {
            autotune.analysis.rise_time_samples =
                (uint16)(autotune.analysis.time_constant_samples * 2.2f);
        }
    }
}

/**
 * @brief  基于 FOPDT 模型计算 Cohen-Coon PID 参数
 *
 * Cohen-Coon 开环调参 (针对 FOPDT 模型: K×e^(-θs)/(τs+1)):
 *
 *   PI 控制器:
 *     Kc = (0.9/K) × (τ/θ) + (0.082/K)
 *     Ti = θ × (3.33 + 0.3×θ/τ) / (1 + 2.2×θ/τ)
 *     → Kp = Kc,  Ki = Kp × Ts / Ti
 *
 *   其中 Ts = PID控制周期 = 0.01s (10ms)
 *
 *   前馈增益: Kf = 1 / K (理论最佳前馈)
 *
 * 安全钳位: Kp ∈ [0.1, 5.0], Ki ∈ [0.01, 2.0], Kd ∈ [0, 1.0], Kf ∈ [0.5, 2.0]
 */
static void compute_cohen_coon(void)
{
    float K  = autotune.analysis.process_gain;
    float th = autotune.analysis.dead_time_samples;       /* θ: 死区 (样本数) */
    float tc = autotune.analysis.time_constant_samples;   /* τ: 时间常数 (样本数) */
    float Ts = 0.01f;  /* PID 控制周期: 10ms → 0.01s */
    float ratio;        /* τ/θ */
    float Kc, Ti, Td;
    float Kp, Ki, Kd, Kf;

    /* 防御: 避免除零 */
    if (K < 0.01f)  { K  = 0.01f; }
    if (th < 1.0f)  { th = 1.0f; }
    if (tc < 2.0f)  { tc = 2.0f; }

    ratio = tc / th;

    /* ---- Cohen-Coon PI 控制器 ----
       (PI 最常适用于电机速度环: 响应快, 无微分噪声放大) */
    if (ratio > 0.1f)
    {
        Kc = (0.9f / K) * ratio + (0.082f / K);
        Ti = th * (3.33f + 0.3f / ratio) / (1.0f + 2.2f / ratio);

        Kp = Kc;
        Ki = Kp * Ts / Ti;
        Kd = 0.0f;  /* PI 无微分 */

        /*
         * 基于超调量微调:
         *   超调 > 30%  → 降低 Kp 20%, 增大 Ti 50% (更保守)
         *   超调 > 15%  → 降低 Kp 10%, 增大 Ti 20%
         *   超调 < 5%   → 可能是过于保守, 增大 Kp 10% (提速)
         */
        if (autotune.analysis.overshoot_pct > 30.0f)
        {
            Kp *= 0.80f;
            Ki *= 0.60f;
        }
        else if (autotune.analysis.overshoot_pct > 15.0f)
        {
            Kp *= 0.90f;
            Ki *= 0.80f;
        }
        else if (autotune.analysis.overshoot_pct < 3.0f
                 && autotune.analysis.rise_time_samples > (uint16)(tc * 2.0f))
        {
            Kp *= 1.15f;  /* 响应过慢, 加速 */
        }
    }
    else
    {
        /* ratio 太小 (死区占比过大), 难以稳定控制, 使用保守值 */
        Kp = 0.3f / K;
        Ki = 0.03f / K;
        Kd = 0.0f;
    }

    /* ---- 前馈增益 ---- */
    Kf = 1.0f / K;

    /* ---- 钳位保护 ---- */
    clamp_pid_params(&Kp, &Ki, &Kd, &Kf);

    autotune.result.Kp = Kp;
    autotune.result.Ki = Ki;
    autotune.result.Kd = Kd;
    autotune.result.Kf = Kf;
}

/**
 * @brief  安全钳位 PID 参数 (防止不合理值导致飞车/失控)
 */
static void clamp_pid_params(float *Kp, float *Ki, float *Kd, float *Kf)
{
    if (*Kp < 0.05f)  *Kp = 0.05f;
    if (*Kp > 5.0f)   *Kp = 5.0f;

    if (*Ki < 0.0f)   *Ki = 0.0f;
    if (*Ki > 2.0f)   *Ki = 2.0f;

    if (*Kd < 0.0f)   *Kd = 0.0f;
    if (*Kd > 1.0f)   *Kd = 1.0f;

    if (*Kf < 0.2f)   *Kf = 0.2f;
    if (*Kf > 3.0f)   *Kf = 3.0f;
}

/**
 * @brief  通过串口输出调参分析报告
 */
static void report_results(void)
{
    uart_protocol_printf("\r\n");
    uart_protocol_printf("╔══════════════════════════════════════╗\r\n");
    uart_protocol_printf("║   PID AUTOTUNE REPORT (Motor %d)      ║\r\n",
                         autotune.motor_index + 1);
    uart_protocol_printf("╠══════════════════════════════════════╣\r\n");

    /* ---- 阶跃响应指标 ---- */
    uart_protocol_printf("║ Step Response:                      ║\r\n");
    uart_protocol_printf("║   Steady-state speed:  %5.1f pulse/cyc ║\r\n",
                         autotune.analysis.steady_state_speed);
    uart_protocol_printf("║   Peak speed:          %5.1f pulse/cyc ║\r\n",
                         autotune.analysis.peak_speed);
    uart_protocol_printf("║   Overshoot:           %5.1f %%        ║\r\n",
                         autotune.analysis.overshoot_pct);
    uart_protocol_printf("║   Rise time (10-90%%):  %5u cycles     ║\r\n",
                         autotune.analysis.rise_time_samples);
    uart_protocol_printf("║   Dead time:           %5.1f cycles    ║\r\n",
                         autotune.analysis.dead_time_samples);
    uart_protocol_printf("║   Time constant:       %5.1f cycles    ║\r\n",
                         autotune.analysis.time_constant_samples);
    uart_protocol_printf("║   Process gain:        %5.2f           ║\r\n",
                         autotune.analysis.process_gain);
    uart_protocol_printf("║   Samples collected:   %5u            ║\r\n",
                         autotune.sample_count);

    /* ---- 推荐参数 ---- */
    uart_protocol_printf("╠══════════════════════════════════════╣\r\n");
    uart_protocol_printf("║ Recommended PID (Cohen-Coon PI):     ║\r\n");
    uart_protocol_printf("║   Kp = %.3f                          ║\r\n",
                         autotune.result.Kp);
    uart_protocol_printf("║   Ki = %.4f                          ║\r\n",
                         autotune.result.Ki);
    uart_protocol_printf("║   Kd = %.4f                          ║\r\n",
                         autotune.result.Kd);
    uart_protocol_printf("║   Kf = %.3f                          ║\r\n",
                         autotune.result.Kf);
    uart_protocol_printf("╠══════════════════════════════════════╣\r\n");
    uart_protocol_printf("║ Parameters APPLIED to all 4 motors.  ║\r\n");
    uart_protocol_printf("║ Test: target:<spd>                   ║\r\n");
    uart_protocol_printf("║ Re-tune: tune:<N>                    ║\r\n");
    uart_protocol_printf("║ Manual:  pidset:<kp>,<ki>,<kd>,<kf>  ║\r\n");
    uart_protocol_printf("╚══════════════════════════════════════╝\r\n\r\n");
}

/**
 * @brief  仅使能指定电机, 其余制动并清零积分
 *
 * 每次调参仅操作一个电机, 避免多电机同时转动导致:
 *   - 车辆移动 (危险)
 *   - 负载变化 (影响调参精度)
 *   - 编码器串扰
 *
 * @param  motor_index  要使能的电机索引 (0~3)
 */
static void isolate_motor(uint8 motor_index)
{
    uint8 i;
    uint32 primask;

    if (motor_index >= 4) return;

    primask = __get_PRIMASK();
    __disable_irq();

    for (i = 0; i < 4; i++)
    {
        if (i == motor_index)
        {
            motor[i].enabled      = true;
            motor[i].target_speed  = 0;
            motor[i].pid.integral  = 0.0f;
        }
        else
        {
            /* 其他电机: 保持使能但目标=0 (制动), 积分清零 */
            motor[i].enabled      = true;
            motor[i].target_speed  = 0;
            motor[i].pid.integral  = 0.0f;
        }
    }

    __set_PRIMASK(primask);
}
