/*********************************************************************************************************************
 * 文件名称          encoder_distance
 * 功能描述          基于正交编码器的 4路独立 距离累计计算 (Odometry) 实现文件
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配编码器        正交编码器 (quadrature encoder) × 4
 *
 * 工作原理:
 *   PIT 中断 → encoder_distance_update()
 *     ├─ 读 4 路编码器原始脉冲 (不清零, 自由运行)
 *     ├─ 差分计算本周期增量 (int16 自然回绕)
 *     ├─ 若 direction_invert=true, 取反增量
 *     ├─ total_pulses += 增量
 *     └─ distance_mm = total_pulses × mm_per_pulse
 *
 * 关键设计:
 *   - 编码器不清零: 使用差分方式, 避免读-清零窗口的脉冲丢失
 *   - int16 回绕安全: 单周期 ≤32767 脉冲时, int16 截断自动处理溢出
 *   - 预计算系数: mm_per_pulse 在 init 时计算, update 时仅乘加, 快速返回
 *   - ISR 一致性: 使用局部变量暂存后再写入 volatile, 避免字段间不一致
 *   - 临界区保护: reset 函数关中断并同步读取编码器, 防止与 ISR 并发写入
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-06-03        Claude Code       first version
 * 2026-06-03        Claude Code       v1.2: reset同步prev_raw_count + int16取反溢出修复 + pi精度 + uint32风格统一
 * 2026-06-03        Claude Code       v1.3: ISR写入顺序注释修正 + int16取反INT16_MIN钳位
 *                                          + is_active防Bus Fault + float精度注释修正
 ********************************************************************************************************************/

#include "encoder_distance.h"

/*============================================================================
 * 全局变量定义
 *============================================================================*/

/**
 * 4 路编码器距离追踪实例
 *
 * 索引 0 = 电机1 (QTIMER1_ENCODER1, A=C0 B=C1)
 * 索引 1 = 电机2 (QTIMER1_ENCODER2, A=C2 B=C24)
 * 索引 2 = 电机3 (QTIMER2_ENCODER1, A=C3 B=C4)
 * 索引 3 = 电机4 (QTIMER2_ENCODER2, A=C5 B=C25)
 *
 * volatile: encoder_dist[] 由 PIT ISR (写) 和主循环 (读) 共享,
 *           禁止编译器将读取优化为寄存器缓存。
 */
volatile encoder_distance_t encoder_dist[4];

/*============================================================================
 * 编码器索引表 (与 pid_speed_control.h 中定义的编码器一致)
 * 用于循环中通过索引访问 encoder_get_count()
 *============================================================================*/
static const encoder_index_enum ENC_IDX[4] =
{
    QTIMER1_ENCODER1,   /* 电机1 编码器 */
    QTIMER1_ENCODER2,   /* 电机2 编码器 */
    QTIMER2_ENCODER1,   /* 电机3 编码器 */
    QTIMER2_ENCODER2    /* 电机4 编码器 */
};

/*============================================================================
 * 公共函数实现
 *============================================================================*/

/**
 * @brief  初始化单路编码器距离计算
 *
 * 初始化内容:
 *   1. 清零累计值 (total_pulses, distance_mm, speed_pulses)
 *   2. 设置编码器参数 (CPR, 轮子周长)
 *   3. 预计算 mm_per_pulse 系数
 *   4. 方向反转默认关闭
 *   5. 标记 first_update, 等下一次 update() 时同步 prev_raw_count
 *
 * 防御性检查:
 *   - motor_index 越界 → 静默返回
 *   - pulses_per_rev == 0 → 静默返回 (防止除零)
 */
void encoder_distance_init(uint8 motor_index, float wheel_diameter_mm,
                           uint16 pulses_per_rev, uint16 update_period_ms)
{
    /* ---- 边界检查 ---- */
    if (motor_index >= 4)
    {
        return;
    }

    /* ---- 防止除零: CPR 必须 > 0 ---- */
    if (pulses_per_rev == 0)
    {
        return;
    }

    /* ---- 清零累计值 ---- */
    encoder_dist[motor_index].total_pulses  = 0;
    encoder_dist[motor_index].distance_mm   = 0.0f;
    encoder_dist[motor_index].speed_pulses  = 0;

    /* ---- 保存参数 ---- */
    encoder_dist[motor_index].pulses_per_rev         = pulses_per_rev;
    encoder_dist[motor_index].wheel_circumference_mm = 3.1415927f * wheel_diameter_mm;
    encoder_dist[motor_index].update_period_ms       = update_period_ms;

    /* ---- 预计算换算系数: mm_per_pulse = 周长 / CPR
           避免在 ISR 中做浮点除法 (除法比乘法慢约 14 倍 @ M7) ---- */
    encoder_dist[motor_index].mm_per_pulse =
        encoder_dist[motor_index].wheel_circumference_mm / (float)pulses_per_rev;

    /* ---- 方向反转默认关闭 (麦轮可能有电机反向安装, 后续单独设置) ---- */
    encoder_dist[motor_index].direction_invert = false;

    /* ---- 标记通道已激活: 只有 is_active==true 的通道才会在 ISR 中被读取
           防止未初始化外设时钟的 QTIMER 被访问导致 Bus Fault ---- */
    encoder_dist[motor_index].is_active = true;

    /* ---- 标记首次更新: 下次 update() 仅同步 prev_raw_count, 不累计距离
           避免编码器当前值 ≠ 0 而产生虚假的初始跳变
           注意: prev_raw_count=0 是无效的占位值, 第一次 update() 会用
           实际 raw_count 覆盖, 永远不会用于差分计算 ---- */
    encoder_dist[motor_index].prev_raw_count = 0;
    encoder_dist[motor_index].first_update    = true;
}

/**
 * @brief  初始化全部 4 路编码器 (统一参数)
 *
 * 对于麦轮车: 4 个轮子通常相同尺寸/编码器规格, 用此函数一次初始化。
 * 若轮径或 CPR 不同, 请分别调用 encoder_distance_init()。
 */
void encoder_distance_init_all(float wheel_diameter_mm,
                               uint16 pulses_per_rev, uint16 update_period_ms)
{
    uint8 i;
    for (i = 0; i < 4; i++)
    {
        encoder_distance_init(i, wheel_diameter_mm, pulses_per_rev, update_period_ms);
    }
}

/**
 * @brief  设置单路编码器的方向反转
 *
 * 麦轮底盘上某些电机可能物理反向安装:
 *   电机正转 → 车轮实际后转 → 编码器正向计数 → 但距离应为负
 * 设置 direction_invert=true 后, 该路脉冲增量自动取反,
 * 使 distance_mm 的符号代表车辆实际运动方向。
 */
void encoder_distance_set_direction_invert(uint8 motor_index, bool invert)
{
    if (motor_index >= 4)
    {
        return;
    }
    encoder_dist[motor_index].direction_invert = invert;
}

/**
 * @brief  更新 4 路距离累计 (在 PIT ISR 中调用)
 *
 * 执行流程 (对每路编码器):
 *   0. 检查 is_active: 未激活通道跳过, 避免访问未初始化外设时钟的 QTIMER 导致 Bus Fault
 *   1. 读取 QTIMER 当前计数 raw_count (int16, 不清零)
 *   2. 首次调用: 仅记录 raw_count → prev_raw_count, speed_pulses=0, 跳过累计
 *   3. 后续调用: delta = raw_count - prev_raw_count
 *   4. 若 direction_invert=true → delta 取反 (INT16_MIN 钳位为 INT16_MAX)
 *   5. total_pulses += delta
 *   6. distance_mm = total_pulses × mm_per_pulse
 *
 * int16 回绕处理:
 *   编码器 raw_count 是自由运行的 int16 (-32768~32767),
 *   到达上限后回绕到下限 (或反之)。差分计算 delta = (int16)(raw - prev)
 *   利用 C 语言的 int16 截断自动处理这种情况:
 *     例: raw=-32768, prev=32767 → (int16)(-65535) = 1 ✓ (正确递增)
 *     例: raw=32767, prev=-32768 → (int16)(65535) = -1 ✓ (正确递减)
 *   前提: 单周期脉冲变化量 ≤ 32767 (在 10ms@500线 下, 此上限对应
 *   ~98,000 RPM, 远超实际可能, 安全余量充足)
 *
 * ISR 数据一致性:
 *   使用局部变量暂存计算结果, 最后一次写入 volatile 字段,
 *   避免 ISR 写了一半被主循环读到中间状态 (虽然 M7 上 32-bit 原子,
 *   但多个字段间不能保证原子性)。
 *
 * 性能注意事项:
 *   - 本函数在 ISR 上下文中执行, 需快速返回
 *   - 每路仅做: 1次寄存器读 + 3次整数运算 + 1次浮点乘法
 *   - 4 路总计 < 2μs @ 600MHz (含 FPU 上下文保存/恢复)
 */
void encoder_distance_update(void)
{
    uint8 i;

    for (i = 0; i < 4; i++)
    {
        int16 raw_count;
        int16 delta;
        int32 new_total;
        float new_dist;

        /* ---- 通道未激活: 跳过此路, 避免访问未初始化外设时钟的
               QTIMER 导致 Bus Fault (HardFault) ---- */
        if (!encoder_dist[i].is_active)
        {
            continue;
        }

        /* ---- 步骤1: 读取编码器当前脉冲累计值 (不清零) ---- */
        raw_count = encoder_get_count(ENC_IDX[i]);

        /* ---- 步骤2: 首次更新 → 仅同步 prev_raw_count, 不累计距离
             目的: 编码器启动时可能在任意位置 (raw_count ≠ 0),
             若直接做差分会产生一个虚假的巨大跳变。
             等待下一个周期 (raw_count 稳定递增) 再开始累计。
             同时清零 speed_pulses, 避免残留上一次会话的旧值。 ---- */
        if (encoder_dist[i].first_update)
        {
            encoder_dist[i].prev_raw_count = raw_count;
            encoder_dist[i].speed_pulses   = 0;
            encoder_dist[i].first_update   = false;
            continue;
        }

        /* ---- 步骤3: 差分计算本周期脉冲增量
             int16 截断自动处理计数器回绕 (详见函数头部注释) ---- */
        delta = (int16)(raw_count - encoder_dist[i].prev_raw_count);
        encoder_dist[i].prev_raw_count = raw_count;

        /* ---- 步骤4: 方向反转处理 (适配麦轮反向安装)
             先提升到 int32 再取反, 并对 INT16_MIN 特殊钳位。
             delta=-32768 (0x8000) 取反 +32768 超出 int16 范围,
             被高位截断回 0x8000 (-32768), 取反失效。
             因此对 INT16_MIN 钳位为 INT16_MAX, 仅此一个边界值受影响。
             Cortex-M7 上三指令完成, 无性能损失。 ---- */
        if (encoder_dist[i].direction_invert)
        {
            if (delta == INT16_MIN)
            {
                delta = INT16_MAX;
            }
            else
            {
                delta = (int16)(-(int32)delta);
            }
        }

        /* ---- 步骤5: 保存本周期增量 (供速度计算使用) ---- */
        encoder_dist[i].speed_pulses = delta;

        /* ---- 步骤6: 累计总脉冲
             使用局部变量暂存, 避免 volatile 重复读取
             int32 范围 ±21亿脉冲, 但 float 尾数仅 24 位:
             精确整数上限 = 2^24 = 16,777,216,
             以 65mm/2000CPR 计 ≈ ±1.71km 内距离精确递增,
             超出后低位舍入, distance_mm 可能跳变。
             对于一般机器人比赛 (数十米级) 精度完全足够。 ---- */
        new_total = encoder_dist[i].total_pulses + (int32)delta;

        /* ---- 步骤7: 换算距离: 脉冲 → 毫米
             使用预计算的 mm_per_pulse, ISR 中仅一次乘法
             读取 mm_per_pulse 到局部变量, 避免 volatile 多次访问 ---- */
        new_dist = (float)new_total * encoder_dist[i].mm_per_pulse;

        /* ---- 步骤8: 一次性写回 volatile 字段
             注意: 单核 Cortex-M7 上主循环无法抢占 ISR, 因此 ISR 写
             这两个字段的过程中不会被主循环读到中间状态。
             但主循环按顺序读取 (先 distance 后 pulses) 时, ISR 可能
             在两次读之间插入并更新全部字段, 导致读到:
               distance_mm(旧) + total_pulses(新) — 旧距离配新脉冲。
             需要严格对齐的应用层, 应在主循环读之前自行关中断保护。 ---- */
        encoder_dist[i].distance_mm   = new_dist;
        encoder_dist[i].total_pulses  = new_total;
    }
}

/**
 * @brief  获取累计距离
 *
 * 边界检查: motor_index ≥ 4 返回 0.0f
 * 线程安全: float (32-bit) 在 ARM Cortex-M7 上单指令 VLDR 原子读取
 */
float encoder_distance_get_mm(uint8 motor_index)
{
    if (motor_index >= 4)
    {
        return 0.0f;
    }
    return encoder_dist[motor_index].distance_mm;
}

/**
 * @brief  获取 4 路平均距离
 *
 * 对于平整路面直线行驶, 4 路距离基本相等, 平均值近似车辆中心位移。
 * 转弯时各路距离不等 (内侧轮距离 < 外侧轮距离),
 * 平均值给出车辆中心的近似行程。
 */
float encoder_distance_get_average_mm(void)
{
    float sum = 0.0f;
    uint8 i;

    for (i = 0; i < 4; i++)
    {
        sum += encoder_dist[i].distance_mm;
    }
    return sum * 0.25f;  /* 乘以 0.25 比除以 4.0 快 (乘法 vs 除法) */
}

/**
 * @brief  获取累计脉冲数
 *
 * 边界检查: motor_index ≥ 4 返回 0
 * 线程安全: int32 在 ARM 32-bit 上单指令 LDR 原子读取
 */
int32 encoder_distance_get_pulses(uint8 motor_index)
{
    if (motor_index >= 4)
    {
        return 0;
    }
    return encoder_dist[motor_index].total_pulses;
}

/**
 * @brief  获取瞬时速度 (毫米/秒)
 *
 * 计算: speed = speed_pulses × mm_per_pulse × (1000 / update_period_ms)
 *
 * 边界检查:
 *   - motor_index ≥ 4  → 返回 0.0f
 *   - update_period_ms == 0 → 返回 0.0f (防止除零)
 *
 * 注意:
 *   速度基于单个周期的脉冲增量, 天然含有量化噪声
 *   (±1 脉冲 = ±(周长/CPR)×(1000/周期) mm/s)。
 *   如需平滑, 请在应用层做低通滤波或滑动平均。
 */
float encoder_distance_get_speed_mm_s(uint8 motor_index)
{
    float pulses_per_second;

    if (motor_index >= 4)
    {
        return 0.0f;
    }

    if (encoder_dist[motor_index].update_period_ms == 0)
    {
        return 0.0f;
    }

    /* 脉冲/秒 = 本周期脉冲 × (1000 / 周期ms) */
    pulses_per_second = (float)encoder_dist[motor_index].speed_pulses
                      * (1000.0f / (float)encoder_dist[motor_index].update_period_ms);

    /* 毫米/秒 = 脉冲/秒 × 毫米/脉冲 */
    return pulses_per_second * encoder_dist[motor_index].mm_per_pulse;
}

/**
 * @brief  获取瞬时速度 (脉冲/控制周期)
 *
 * 返回本周期脉冲增量, 与 PID 控制器使用相同单位,
 * 可直接与 motor[i].current_speed 对比验证编码器读数一致性。
 */
int16 encoder_distance_get_speed_pulses(uint8 motor_index)
{
    if (motor_index >= 4)
    {
        return 0;
    }
    return encoder_dist[motor_index].speed_pulses;
}

/**
 * @brief  将 mm/s 转换为 PID 目标速度单位 (脉冲/控制周期)
 *
 * 转换公式:
 *   pulses_per_cycle = speed_mm_s × (update_period_ms / 1000.0) / mm_per_pulse
 *                    = speed_mm_s × update_period_ms / (1000 × mm_per_pulse)
 *
 * 例: 65mm 轮径, 2000CPR, 10ms 周期
 *     mm_per_pulse = π×65/2000 = 0.1021mm
 *     500mm/s → 500 × 10 / (1000 × 0.1021) = 49 脉冲/周期
 *
 * 注意: 结果为 int16, 低速可能截断为 0 (最小可检测速度 ≈ 10mm/s
 *       对于 500 线编码器)。如需更低速度, 降低 update_period_ms。
 */
int16 encoder_distance_mm_s_to_target(uint8 motor_index, float speed_mm_s)
{
    float result;

    if (motor_index >= 4)
    {
        return 0;
    }

    if (encoder_dist[motor_index].mm_per_pulse < 0.0001f
        || encoder_dist[motor_index].update_period_ms == 0)
    {
        return 0;  /* 参数未初始化或无效, 防止除零 */
    }

    result = speed_mm_s
           * (float)encoder_dist[motor_index].update_period_ms
           / (1000.0f * encoder_dist[motor_index].mm_per_pulse);

    /* 钳位到 int16 范围 (防止极端参数下溢出) */
    if (result > 32767.0f)
    {
        return 32767;
    }
    if (result < -32768.0f)
    {
        return -32768;
    }

    return (int16)result;
}

/**
 * @brief  清零单路距离
 *
 * 清零项: total_pulses, distance_mm, speed_pulses
 * 保留项: prev_raw_count (差分连续性), first_update (已过首次),
 *         direction_invert / mm_per_pulse / pulses_per_rev /
 *         wheel_circumference_mm / update_period_ms (参数)
 *
 * 临界区保护:
 *   关中断 → 写三个字段 → 恢复中断。
 *   如果不关中断, ISR 可能在两次写之间抢占:
 *     Main:  total_pulses = 0    // 写1完成
 *     ISR:   total_pulses += 50, distance_mm = 5.1   // ISR更新
 *     Main:  distance_mm = 0.0f  // 写2 覆盖了 ISR 的 5.1!
 *     结果: 脉冲=50, 距离=0 → 不一致。
 *   关中断后, 三个字段要么全部旧值, 要么全部新值 (清零),
 *   不存在混合状态。
 */
void encoder_distance_reset(uint8 motor_index)
{
    uint32 primask;

    if (motor_index >= 4)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();  /* 临界区开始: 防止 ISR 抢占造成数据不一致 */

    encoder_dist[motor_index].total_pulses = 0;
    encoder_dist[motor_index].distance_mm  = 0.0f;
    encoder_dist[motor_index].speed_pulses = 0;

    /* 同步 prev_raw_count: 在临界区内读取编码器当前位置,
       确保下一个 ISR 周期的 delta 只包含复位之后的运动。
       encoder_get_count() 是纯寄存器读取, 在临界区内调用安全。 */
    encoder_dist[motor_index].prev_raw_count =
        encoder_get_count(ENC_IDX[motor_index]);

    __set_PRIMASK(primask);  /* 临界区结束 */
}

/**
 * @brief  清零全部 4 路距离
 *
 * 典型用法:
 *   encoder_distance_reset_all();  // 起点清零
 *   start_motors();
 *   while (encoder_distance_get_average_mm() < 2000.0f) { ... } // 行驶 2 米
 *   stop_motors();
 *
 * 采用统一临界区 (一次关中断清零全部 4 路),
 * 避免分 4 次关/开中断的额外开销。
 */
void encoder_distance_reset_all(void)
{
    uint8 i;
    uint32 primask;

    primask = __get_PRIMASK();
    __disable_irq();  /* 临界区开始 */

    for (i = 0; i < 4; i++)
    {
        encoder_dist[i].total_pulses = 0;
        encoder_dist[i].distance_mm  = 0.0f;
        encoder_dist[i].speed_pulses = 0;

        /* 同步 prev_raw_count: 在临界区内读取当前编码器位置,
           确保复位后第一个 ISR delta 仅包含复位之后的运动 */
        encoder_dist[i].prev_raw_count =
            encoder_get_count(ENC_IDX[i]);
    }

    __set_PRIMASK(primask);  /* 临界区结束 */
}
