/*********************************************************************************************************************
 * 文件名称          pid_autotune
 * 功能描述          PID 速度控制自动调参模块: 单电机步阶响应法 (Step Response Method)
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式)
 *
 * 调参策略:
 *   单电机逐一调参: 每次仅使能一个电机, 其余保持制动
 *   步阶响应法:  施加阶跃目标速度 → 采集速度响应曲线 → 分析系统特性 → 计算最优参数
 *   分析方法:    Cohen-Coon 开环调参法 + 闭环微调
 *
 *   状态机流程:
 *     IDLE → PRIMING (等待电机静止) → STEP_RISE (施加阶跃, 等待上升)
 *     → SETTLING (等待稳态) → ANALYZING (计算参数) → DONE (报告结果) → IDLE
 *
 * 串口指令 (在 main.c 中处理):
 *   tune:<motor>        启动电机<1~4>的自动调参, 如 tune:1
 *   tune:stop           停止当前调参
 *   pidset:<kp>,<ki>,<kd>,<kf>  手动设置全部 4 路 PID 参数
 *
 * 使用说明:
 *   1. 编译前确保 pid_autotune.c 加入工程
 *   2. main.c 主循环中调用 pid_autotune_poll() 执行状态机
 *   3. pid_autotune_collect_sample() 由 PIT ISR 调用 (每 10ms), 采集速度样本
 *   4. 调参期间电机将旋转, 请确保车辆已架起 (车轮悬空) 或处于安全环境
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-07        Claude Code       first version: 步阶响应自动调参
 ********************************************************************************************************************/

#ifndef _pid_autotune_h_
#define _pid_autotune_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 调参配置宏
 *============================================================================*/

/** @brief 最大采集样本数 (200样本 × 10ms = 2秒, 足够捕获完整阶跃响应) */
#define AUTOTUNE_MAX_SAMPLES        (200)

/** @brief 阶跃目标速度 (编码脉冲/10ms, 安全中等速度, 避免飞车) */
#define AUTOTUNE_STEP_TARGET        (40)

/** @brief 极性检测最长等待样本数 (超时后强制启用 PID) */
#define AUTOTUNE_DETECT_TIMEOUT     (30)

/** @brief 极性检测速度阈值 (|speed| > 此值判定电机已转动) */
#define AUTOTUNE_DETECT_THRESHOLD   (3)

/** @brief 预激励等待周期数 (确保电机从静止开始, 避免初始速度残留干扰分析) */
#define AUTOTUNE_PRIME_CYCLES       (20)

/** @brief 稳态判定窗口样本数 (最后 N 个样本用于计算稳态均值) */
#define AUTOTUNE_STEADY_WINDOW      (30)

/** @brief 稳态判定阈值: 窗口内标准差 < 均值的此比例时判定为稳定 */
#define AUTOTUNE_STEADY_THRESHOLD   (0.05f)

/*============================================================================
 * 调参状态机枚举
 *============================================================================*/
typedef enum
{
    TUNE_IDLE       = 0,   /**< 空闲, 等待指令                               */
    TUNE_PRIMING    = 1,   /**< 预激励: 使能 PID 但目标=0, 确认电机静止       */
    TUNE_STEP_RISE  = 2,   /**< 阶跃上升: 施加目标速度, 采集上升沿数据        */
    TUNE_SETTLING   = 3,   /**< 等待稳态: 继续采集直到速度稳定                */
    TUNE_ANALYZING  = 4,   /**< 分析计算: 处理采集数据, 计算 PID 参数         */
    TUNE_DONE       = 5,   /**< 调参完成: 报告结果, 等待确认                  */
    TUNE_ABORTED    = 6    /**< 调参中止: 用户取消或异常                       */
} autotune_state_t;

/*============================================================================
 * 阶跃响应分析结果结构体
 *============================================================================*/
typedef struct
{
    float   steady_state_speed;   /**< 稳态速度 (最后窗口的均值, 脉冲/周期)    */
    float   overshoot_pct;        /**< 超调百分比 (峰值-稳态)/稳态×100          */
    float   peak_speed;           /**< 峰值速度 (脉冲/周期)                     */
    uint16  rise_time_samples;    /**< 上升时间 (10%→90% 稳态的样本数)         */
    uint16  settle_time_samples;  /**< 调节时间 (±5% 稳态的样本数)             */
    float   dead_time_samples;    /**< 纯滞后时间 (阶跃到首次响应的样本数)      */
    float   process_gain;         /**< 过程增益: 稳态速度 / 阶跃目标             */
    float   time_constant_samples;/**< 时间常数: 达到 63.2% 稳态的样本数          */
} autotune_analysis_t;

/*============================================================================
 * PID 参数推荐结果结构体
 *============================================================================*/
typedef struct
{
    float   Kp;                   /**< 推荐比例增益 (P)                         */
    float   Ki;                   /**< 推荐积分增益 (I)                         */
    float   Kd;                   /**< 推荐微分增益 (D)                         */
    float   Kf;                   /**< 推荐前馈增益 (F)                         */
} autotune_pid_result_t;

/*============================================================================
 * 调参实例结构体 (全局单例)
 *============================================================================*/
typedef struct
{
    uint8               motor_index;        /**< 当前调参的电机索引 (0~3)       */
    autotune_state_t    state;              /**< 调参状态机当前状态              */
    uint16              sample_count;       /**< 已采集样本数                    */
    uint16              prime_count;        /**< 预激励周期计数                  */
    int16               step_target;        /**< 阶跃目标速度                    */
    int16               speed_samples[AUTOTUNE_MAX_SAMPLES];  /**< 速度样本缓冲  */
    int16               duty_samples[AUTOTUNE_MAX_SAMPLES];   /**< 占空比样本缓冲 */
    uint16              settle_check_count; /**< 稳态判定连续满足次数            */
    autotune_analysis_t analysis;           /**< 阶跃响应分析结果               */
    autotune_pid_result_t result;           /**< 推荐 PID 参数                  */
    uint8               sample_ready;       /**< 新样本就绪标志 (ISR→主循环)    */
    bool                pid_engaged;        /**< PID 反馈已启用 (极性检测完成)   */
} pid_autotune_t;

/*============================================================================
 * 全局变量声明 (在 pid_autotune.c 中定义)
 *============================================================================*/
extern pid_autotune_t autotune;             /**< 调参实例, ISR 和主循环共享     */

/*============================================================================
 * 函数声明
 *============================================================================*/

/**
 * @brief  初始化自动调参模块
 * @note   清零所有状态, 设置默认参数。
 *         必须在 clock_init() 和 pid_speed_control_init() 之后调用。
 */
void pid_autotune_init(void);

/**
 * @brief  启动单电机自动调参
 * @param  motor_index  电机索引 (0~3, 对应电机1~4)
 * @param  step_target  阶跃目标速度 (编码脉冲/控制周期)
 *                      建议值: 50~150 (中等速度, 不宜过高以免危险)
 *                      传入 0 则使用默认值 AUTOTUNE_STEP_TARGET
 * @note   启动后调参会自动完成: 预激励→阶跃→采集→分析→报告
 *         调参期间该电机会旋转, 请确保车轮悬空!
 *         前一次调参未完成时调用会先中止前次再启动新调参。
 */
void pid_autotune_start(uint8 motor_index, int16 step_target);

/**
 * @brief  停止当前调参
 * @note   立即中止, 所有电机制动, 恢复待机状态。
 */
void pid_autotune_stop(void);

/**
 * @brief  采集速度样本 (由 PIT ISR 调用, 每 10ms)
 * @note   在 pid_speed_control_update() 之后调用。
 *         仅在 TUNE_STEP_RISE / TUNE_SETTLING 状态下采集数据。
 *         若样本数达到上限, 自动触发状态迁移 → TUNE_ANALYZING。
 */
void pid_autotune_collect_sample(void);

/**
 * @brief  调参状态机轮询 (主循环调用)
 * @note   每 10ms 调用一次 (与遥测同频)。
 *         处理状态迁移: TUNE_ANALYZING→分析计算, TUNE_DONE→串口报告。
 *         分析阶段耗时 <1ms (纯整数+浮点运算), 不会阻塞。
 */
void pid_autotune_poll(void);

/*============================================================================
 * 串口可调参数 (通过 at_* 命令修改, 无需重新编译烧录)
 *============================================================================*/

/** @brief 检测阶段前馈增益 (纯前馈, Kp=Ki=Kd=0) */
extern float   g_at_detect_kf;

/** @brief 检测后 PID 比例增益 */
extern float   g_at_pid_kp;

/** @brief 检测后 PID 积分增益 */
extern float   g_at_pid_ki;

/** @brief 检测后 PID 微分增益 */
extern float   g_at_pid_kd;

/** @brief 检测后 PID 前馈增益 */
extern float   g_at_pid_kf;

/** @brief 极性检测超时样本数 (超时后强制启用 PID) */
extern uint16  g_at_detect_timeout;

/** @brief 极性检测速度阈值 (|speed| > 此值判定电机已转动) */
extern int16   g_at_detect_thresh;

/** @brief 阶跃目标速度 (编码脉冲/10ms, 默认20) */
extern int16   g_at_step_target;

/**
 * @brief  通过串口输出所有可调参数 (at_show 命令)
 */
void pid_autotune_show_params(void);

#endif /* _pid_autotune_h_ */
