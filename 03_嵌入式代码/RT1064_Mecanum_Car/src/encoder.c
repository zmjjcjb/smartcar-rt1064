/**
 * @file    encoder.c
 * @brief   编码器模块实现
 * @note    逐飞库 QTIMER 正交解码
 */

#include "encoder.h"

// ============================================
// 逐飞库编码器通道定义
// ============================================
// 左前编码器: QTIMER1_ENCODER1 (C0/C1)
#define ENC_FL_INDEX        QTIMER1_ENCODER1
#define ENC_FL_CH1          QTIMER1_ENCODER1_CH1_C0
#define ENC_FL_CH2          QTIMER1_ENCODER1_CH2_C1

// 右前编码器: QTIMER1_ENCODER2 (C2/C24)
#define ENC_FR_INDEX        QTIMER1_ENCODER2
#define ENC_FR_CH1          QTIMER1_ENCODER2_CH1_C2
#define ENC_FR_CH2          QTIMER1_ENCODER2_CH2_C24

// 左后编码器: QTIMER2_ENCODER1 (C3/C4)
#define ENC_RL_INDEX        QTIMER2_ENCODER1
#define ENC_RL_CH1          QTIMER2_ENCODER1_CH1_C3
#define ENC_RL_CH2          QTIMER2_ENCODER1_CH2_C4

// 右后编码器: QTIMER3_ENCODER2 (B18/B19)
#define ENC_RR_INDEX        QTIMER3_ENCODER2
#define ENC_RR_CH1          QTIMER3_ENCODER2_CH1_B18
#define ENC_RR_CH2          QTIMER3_ENCODER2_CH2_B19

// 编码器索引数组
static const encoder_index_enum encoder_index[MOTOR_COUNT] = {
    ENC_FL_INDEX,
    ENC_FR_INDEX,
    ENC_RL_INDEX,
    ENC_RR_INDEX
};

// 编码器数据存储
static encoder_data_t encoder_data[MOTOR_COUNT];

/**
 * @brief   编码器初始化
 */
void encoder_init(void) {
    // 初始化4个编码器通道 (正交解码模式)
    encoder_quad_init(ENC_FL_INDEX, ENC_FL_CH1, ENC_FL_CH2);
    encoder_quad_init(ENC_FR_INDEX, ENC_FR_CH1, ENC_FR_CH2);
    encoder_quad_init(ENC_RL_INDEX, ENC_RL_CH1, ENC_RL_CH2);
    encoder_quad_init(ENC_RR_INDEX, ENC_RR_CH1, ENC_RR_CH2);
    
    // 清零
    encoder_clear_all();
    
    DEBUG_PRINTF("[ENCODER] Initialized. PPR: %d\r\n", ENCODER_PPR);
}

/**
 * @brief   获取编码器脉冲数 (单次读取)
 * @param   motor_id    电机编号
 * @return  上次清除后的脉冲数
 */
int16 encoder_get_count(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return 0;
    return encoder_get_count(encoder_index[motor_id]);
}

/**
 * @brief   清除编码器计数
 */
void encoder_clear_count(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return;
    encoder_clear_count(encoder_index[motor_id]);
}

/**
 * @brief   获取编码器累计值
 */
int32 encoder_get_total(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return 0;
    return encoder_data[motor_id].total_count;
}

/**
 * @brief   清除所有编码器累计值
 */
void encoder_clear_all(void) {
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        encoder_data[i].count = 0;
        encoder_data[i].speed = 0;
        encoder_data[i].total_count = 0;
        encoder_clear_count(i);
    }
}

/**
 * @brief   更新所有编码器速度
 * @note    在定时器中断中调用，建议周期10ms
 */
void encoder_update_speed(void) {
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        // 读取单次计数值
        int16 count = encoder_get_count(i);
        
        // 清除单次计数
        encoder_clear_count(i);
        
        // 累加到总计数
        encoder_data[i].total_count += count;
        encoder_data[i].count = count;
        
        // 计算速度 (脉冲/周期)
        encoder_data[i].speed = count;
    }
}

/**
 * @brief   获取电机速度
 */
int16 encoder_get_speed(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return 0;
    return encoder_data[motor_id].speed;
}