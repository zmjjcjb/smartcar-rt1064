/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          imu660ra_yaw
 * 功能描述          IMU660RA 偏航角 (Z轴) 计算模块
 *
 * 算法流程:
 *   ┌──────────────┐
 *   │ 读取 gyro_z  │  ← 由 imu660ra_driver_pit_handler() 更新
 *   └──────┬───────┘
 *          ▼
 *   ┌──────────────┐
 *   │ 减去零偏值    │  ← 校准阶段采集的 imu660ra_gyro_z_bias
 *   └──────┬───────┘
 *          ▼
 *   ┌──────────────┐
 *   │ FIFO 入队     │  ← 环形缓冲 + 滚动和递推 (O(1) 无循环)
 *   └──────┬───────┘
 *          ▼
 *   ┌──────────────┐
 *   │ 滑动窗口均值  │  ← avg = running_sum / fifo_cnt
 *   └──────┬───────┘
 *          ▼
 *   ┌──────────────┐
 *   │ 死区判断      │  ← |avg| < YAW_DEAD_ZONE → 清零 (滤波后判定, 避免噪声粘滞)
 *   └──────┬───────┘
 *          ▼
 *   ┌──────────────┐
 *   │ 二阶梯形积分  │  ← Δangle = (prev_rate + current_rate) / 2 × dt
 *   └──────────────┘
 *
 * 优化说明 (2026-07-08):
 *  ① 校准同步: system_delay_ms → volatile 标志位阻塞同步, 采样严格对齐 PIT 中断
 *  ② 积分精度: 矩形积分 → 二阶梯形积分 (Trapezoidal), 动态工况误差减半
 *  ③ 算力开销: FIFO for 循环全量求和 → running_sum 滚动和递推 (O(n)→O(1))
 *  ④ 死区副作用: 原始数据死区 → 滤波后死区, 消除极低速"粘滞"死点
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 开发环境          MDK 5.33
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-04        Claude Code        first version
 * 2026-07-08        Claude Code        四项优化: PIT同步校准/梯形积分/滚动和/死区后移
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "imu660ra_driver.h"
#include "imu660ra_yaw.h"

/*============================================================================
 * 内部静态变量
 *============================================================================*/

/** @brief FIFO 环形缓冲区 (存储减零偏后的陀螺仪原始值) */
static int16 fifo[YAW_FIFO_SIZE];

/** @brief FIFO 写入索引 (指向下一次写入位置) */
static uint8 fifo_idx;

/** @brief FIFO 有效数据计数 (0 ~ YAW_FIFO_SIZE, 填满后不再增长) */
static uint8 fifo_cnt;

/** @brief FIFO 滚动和 — "加新减旧"递推维护, 避免每次 for 循环全量求和
 *         int32 足够容纳 8 × ±32767 = ±262k */
static int32 running_sum;

/** @brief 上一次滤波后的角速度 (°/s), 用于二阶梯形积分 */
static float prev_rate;

/** @brief 模块就绪标志: 0=未初始化, 1=已就绪 */
static uint8 ready;

/*============================================================================
 * 全局变量 (供外部读取)
 *============================================================================*/

float   imu660ra_yaw_angle;           /* 偏航角 (°) */
float   imu660ra_yaw_rate;            /* 滤波后 Z 轴角速度 (°/s) */
int16   imu660ra_gyro_z_bias;         /* Z 轴零偏值 (校准所得) */
volatile uint8 imu660ra_yaw_sample_ready;  /* 采样就绪标志 (ISR→校准同步) */

/*============================================================================
 * 公开函数
 *============================================================================*/

/**
 * @brief  偏航角模块初始化 — 采集静止零偏
 *
 * @note   校准期间 IMU 必须保持静止!
 *         校准流程:
 *         1. 等待 PIT ISR 置位 sample_ready → 读取 gyro_z → 累加
 *         2. 重复 YAW_CALIB_SAMPLES 次 (200 次 → 1 秒)
 *         3. 计算算术平均值作为零偏值
 *         4. 清零偏航角、FIFO 和积分状态
 *
 *         依赖: 必须先调用 imu660ra_driver_init() 启动 PIT 定时读取
 *         使用 volatile 标志位同步, 确保每个采样严格对应一次独立的 PIT 中断,
 *         避免 system_delay_ms() 的节拍漂移
 */
uint8 imu660ra_yaw_init(void)
{
    int32 sum = 0;      /* int32 足够容纳 1000 × ±32767 ≈ ±32M */
    uint16 i;

    /* ---- 阶段 1: 采集零偏样本 (PIT 硬件标志位轮询, 不依赖中断) ---- */
    for (i = 0; i < YAW_CALIB_SAMPLES; i++)
    {
        /* 直接轮询 PIT 硬件状态寄存器:
         * PIT_CH0 已在 imu660ra_driver_init() 中启动 (5ms 周期),
         * 定时器到期后硬件自动置标志位, 无需 ISR 参与.
         * 这样在全局中断关闭阶段也能完成校准, 采样间隔仍严格 5ms. */
        while (!pit_flag_get(IMU660RA_DRIVER_PIT_CH))
        {
            /* 空转等待 — PIT 硬件计数器到期后自动置位 */
        }
        pit_flag_clear(IMU660RA_DRIVER_PIT_CH);

        /* 手动读取 IMU 陀螺仪数据 (等同 ISR 中 imu660ra_driver_pit_handler) */
        imu660ra_driver_pit_handler();

        /* 读取并累加陀螺仪 Z 轴原始数据 */
        sum += imu660ra_gyro_z;
    }

    /* ---- 阶段 2: 计算零偏值 ---- */
    imu660ra_gyro_z_bias = (int16)(sum / YAW_CALIB_SAMPLES);

    /* ---- 阶段 3: 初始化 FIFO、积分状态和角度 ---- */
    fifo_idx    = 0;
    fifo_cnt    = 0;
    running_sum = 0;
    prev_rate   = 0.0f;
    imu660ra_yaw_angle = 0.0f;
    imu660ra_yaw_rate  = 0.0f;

    ready = 1;
    return 0;
}

/**
 * @brief  偏航角更新 — PIT ISR 中每 5ms 调用一次
 *
 * @note   处理流程 (按顺序):
 *         1. 置 sample_ready (校准同步)
 *         2. 读 gyro_z → 减零偏 → 得 corrected
 *         3. FIFO 入队 + 滚动和递推: running_sum += new - old (O(1))
 *         4. 均值滤波: avg = running_sum / fifo_cnt
 *         5. 死区判断: |avg| < YAW_DEAD_ZONE → 清零 (滤波后判定, 避免粘滞)
 *         6. 二阶梯形积分: Δangle = (prev_rate + current_rate) / 2 × dt
 *
 *         执行时间: ~数 μs (仅整数运算+少量浮点, 无循环, 无 SPI 开销)
 */
void imu660ra_yaw_update(void)
{
    int16 raw, corrected;
    float avg;

    /* ---- 步骤 0: 置采样就绪标志 (供校准时同步) ---- */
    imu660ra_yaw_sample_ready = 1;

    /* 未完成校准则不执行后续处理 */
    if (!ready)
    {
        return;
    }

    /* ---- 步骤 1: 读取原始数据, 减零偏 ---- */
    raw = imu660ra_gyro_z;
    corrected = raw - imu660ra_gyro_z_bias;

    /* ---- 步骤 2: FIFO 入队 + 滚动和递推 (O(1) 无循环) ---- */
    /* 队满时: 减去即将被覆盖的最旧值, 再加新值 */
    if (fifo_cnt >= YAW_FIFO_SIZE)
    {
        running_sum -= fifo[fifo_idx];
    }

    fifo[fifo_idx] = corrected;
    running_sum   += corrected;

    fifo_idx = (fifo_idx + 1) % YAW_FIFO_SIZE;
    if (fifo_cnt < YAW_FIFO_SIZE)
    {
        fifo_cnt++;
    }

    /* ---- 步骤 3: 滑动窗口均值 ---- */
    avg = (float)running_sum / fifo_cnt;

    /* ---- 步骤 4: 死区判断 (滤波后判定, 消除噪声粘滞) ---- */
    /* 在滤波后的均值上做死区: 随机噪声被平滑后趋近于零,
     * 而真正的低速转动能稳定维持在阈值以上, 不会被误杀 */
    if (avg >= -YAW_DEAD_ZONE && avg <= YAW_DEAD_ZONE)
    {
        avg = 0.0f;
    }

    /* ---- 步骤 5: 转换为 °/s ---- */
    imu660ra_yaw_rate = avg / imu660ra_transition_factor[1];

    /* ---- 步骤 6: 二阶梯形积分 ---- */
    /* 梯形法则: Δangle = (ω_prev + ω_curr) / 2 × Δt
     * 比矩形积分在动态旋转时精度更高, 误差量级从 O(Δt²) 降至 O(Δt³)
     *
     * 首次调用时 prev_rate=0, 等效于矩形积分, 引入的半个采样周期误差
     * 在校准后的第一个 5ms 内可忽略 */
    imu660ra_yaw_angle += (prev_rate + imu660ra_yaw_rate) / 2.0f
                        * (IMU660RA_DRIVER_PIT_PERIOD_MS / 1000.0f);

    prev_rate = imu660ra_yaw_rate;
		
		/* ---- 步骤 7: 角度规范化 (-180 到 180) ---- */
    /* 确保角度始终处于 (-180, 180] 区间内 */
    while (imu660ra_yaw_angle > 180.0f)
    {
        imu660ra_yaw_angle -= 360.0f;
    }
    while (imu660ra_yaw_angle <= -180.0f)
    {
        imu660ra_yaw_angle += 360.0f;
    }
}

/**
 * @brief  获取当前偏航角
 * @return float  偏航角 (°), 正值为逆时针 (右手定则, Z 轴向上)
 */
float imu660ra_yaw_get_angle(void)
{
    return imu660ra_yaw_angle;
}

/**
 * @brief  偏航角归零 + 清空 FIFO
 * @note   调用后 yaw_angle=0, yaw_rate=0, prev_rate=0, running_sum=0, FIFO 清空
 *         典型用例: 机器人转向完成后重新标定参考方向
 */
void imu660ra_yaw_reset(void)
{
    /* 关中断, 防止 ISR 在 reset 中途读写同一变量 */
    interrupt_global_disable();

    imu660ra_yaw_angle = 0.0f;
    imu660ra_yaw_rate  = 0.0f;
    prev_rate   = 0.0f;
    fifo_idx    = 0;
    fifo_cnt    = 0;
    running_sum = 0;

    interrupt_global_enable(1);
}
