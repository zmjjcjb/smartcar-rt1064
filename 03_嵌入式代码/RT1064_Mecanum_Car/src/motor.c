/**
 * @file    motor.c
 * @brief   电机控制模块实现
 * @note    DRV8701E驱动芯片控制
 */

#include "motor.h"

// 电机PWM值记录
static int16 motor_pwm[MOTOR_COUNT] = {0};

/**
 * @brief   电机初始化
 */
void motor_init(void) {
    // 方向控制引脚初始化为GPIO输出，默认低电平
    gpio_init(MOTOR_FL_IN1_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_FL_IN2_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_FR_IN1_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_FR_IN2_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_RL_IN1_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_RL_IN2_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_RR_IN1_PIN, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(MOTOR_RR_IN2_PIN, GPO, 0, GPIO_PIN_CONFIG);
    
    // PWM初始化 (20kHz, 占空比0)
    pwm_init(MOTOR_FL_PWM_CH, PWM_FREQ, 0);
    pwm_init(MOTOR_FR_PWM_CH, PWM_FREQ, 0);
    pwm_init(MOTOR_RL_PWM_CH, PWM_FREQ, 0);
    pwm_init(MOTOR_RR_PWM_CH, PWM_FREQ, 0);
    
    DEBUG_PRINTF("[MOTOR] Initialized. PWM Freq: %dHz\r\n", PWM_FREQ);
}

/**
 * @brief   设置单个电机速度
 * @param   motor_id    电机编号
 * @param   speed       速度值 (-1000 ~ +1000)
 */
void motor_set_speed(uint8 motor_id, int16 speed) {
    gpio_pin_enum in1_pin, in2_pin;
    pwm_channel_enum pwm_ch;
    
    // 根据电机ID选择引脚
    switch(motor_id) {
        case MOTOR_FL:
            in1_pin = MOTOR_FL_IN1_PIN;
            in2_pin = MOTOR_FL_IN2_PIN;
            pwm_ch = MOTOR_FL_PWM_CH;
            break;
        case MOTOR_FR:
            in1_pin = MOTOR_FR_IN1_PIN;
            in2_pin = MOTOR_FR_IN2_PIN;
            pwm_ch = MOTOR_FR_PWM_CH;
            break;
        case MOTOR_RL:
            in1_pin = MOTOR_RL_IN1_PIN;
            in2_pin = MOTOR_RL_IN2_PIN;
            pwm_ch = MOTOR_RL_PWM_CH;
            break;
        case MOTOR_RR:
            in1_pin = MOTOR_RR_IN1_PIN;
            in2_pin = MOTOR_RR_IN2_PIN;
            pwm_ch = MOTOR_RR_PWM_CH;
            break;
        default:
            return;
    }
    
    // 速度限幅
    speed = LIMIT(speed, -PWM_DUTY_MAX, PWM_DUTY_MAX);
    
    // 方向控制
    if (speed > 0) {
        // 正转: IN1=1, IN2=0
        gpio_set_level(in1_pin, 1);
        gpio_set_level(in2_pin, 0);
    } else if (speed < 0) {
        // 反转: IN1=0, IN2=1
        gpio_set_level(in1_pin, 0);
        gpio_set_level(in2_pin, 1);
        speed = -speed;  // 转为正数设置PWM
    } else {
        // 停止: IN1=0, IN2=0 (滑行)
        gpio_set_level(in1_pin, 0);
        gpio_set_level(in2_pin, 0);
    }
    
    // 设置PWM占空比
    pwm_set_duty(pwm_ch, speed);
    
    // 记录PWM值
    motor_pwm[motor_id] = speed;
}

/**
 * @brief   获取电机PWM值
 */
int16 motor_get_speed(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return 0;
    return motor_pwm[motor_id];
}

/**
 * @brief   所有电机停止
 */
void motor_stop_all(void) {
    motor_set_speed(MOTOR_FL, 0);
    motor_set_speed(MOTOR_FR, 0);
    motor_set_speed(MOTOR_RL, 0);
    motor_set_speed(MOTOR_RR, 0);
}

/**
 * @brief   所有电机刹车
 * @note    刹车: IN1=1, IN2=1
 */
void motor_brake_all(void) {
    // 刹车模式: IN1=1, IN2=1
    gpio_set_level(MOTOR_FL_IN1_PIN, 1);
    gpio_set_level(MOTOR_FL_IN2_PIN, 1);
    gpio_set_level(MOTOR_FR_IN1_PIN, 1);
    gpio_set_level(MOTOR_FR_IN2_PIN, 1);
    gpio_set_level(MOTOR_RL_IN1_PIN, 1);
    gpio_set_level(MOTOR_RL_IN2_PIN, 1);
    gpio_set_level(MOTOR_RR_IN1_PIN, 1);
    gpio_set_level(MOTOR_RR_IN2_PIN, 1);
    
    // PWM输出0
    pwm_set_duty(MOTOR_FL_PWM_CH, 0);
    pwm_set_duty(MOTOR_FR_PWM_CH, 0);
    pwm_set_duty(MOTOR_RL_PWM_CH, 0);
    pwm_set_duty(MOTOR_RR_PWM_CH, 0);
    
    // 记录清零
    motor_pwm[MOTOR_FL] = 0;
    motor_pwm[MOTOR_FR] = 0;
    motor_pwm[MOTOR_RL] = 0;
    motor_pwm[MOTOR_RR] = 0;
}