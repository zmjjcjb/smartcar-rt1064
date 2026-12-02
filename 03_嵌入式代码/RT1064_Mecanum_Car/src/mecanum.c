/**
 * @file    mecanum.c
 * @brief   麦轮运动学模块实现
 * @note    麦克纳姆轮全向移动控制
 */

#include "mecanum.h"
#include "motor.h"
#include "encoder.h"

// ============================================
// 私有变量
// ============================================
static velocity_t current_velocity = {0, 0, 0};
static int16 target_speed[MOTOR_COUNT] = {0};
static int16 current_speed[MOTOR_COUNT] = {0};

// PID控制器
static pid_t motor_pid[MOTOR_COUNT];

// 默认PID参数
#define DEFAULT_KP          2.0f
#define DEFAULT_KI          0.5f
#define DEFAULT_KD          0.1f
#define DEFAULT_INTEGRAL_LIMIT  500.0f

/**
 * @brief   PID初始化
 */
static void pid_init(void) {
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        motor_pid[i].kp = DEFAULT_KP;
        motor_pid[i].ki = DEFAULT_KI;
        motor_pid[i].kd = DEFAULT_KD;
        motor_pid[i].error = 0;
        motor_pid[i].last_error = 0;
        motor_pid[i].integral = 0;
        motor_pid[i].output = 0;
        motor_pid[i].integral_limit = DEFAULT_INTEGRAL_LIMIT;
    }
}

/**
 * @brief   PID计算
 * @param   pid     PID结构体指针
 * @param   target  目标值
 * @param   current 当前值
 * @return  PID输出
 */
static float pid_calc(pid_t *pid, float target, float current) {
    pid->error = target - current;
    
    // 积分累加 (带限幅)
    pid->integral += pid->error;
    pid->integral = LIMIT(pid->integral, -pid->integral_limit, pid->integral_limit);
    
    // 微分
    float derivative = pid->error - pid->last_error;
    
    // PID输出
    pid->output = pid->kp * pid->error + 
                  pid->ki * pid->integral + 
                  pid->kd * derivative;
    
    // 保存误差
    pid->last_error = pid->error;
    
    return pid->output;
}

/**
 * @brief   麦轮控制初始化
 */
void mecanum_init(void) {
    // 初始化电机
    motor_init();
    
    // 初始化编码器
    encoder_init();
    
    // 初始化PID
    pid_init();
    
    // 停止
    mecanum_stop();
    
    DEBUG_PRINTF("[MECANUM] Initialized.\r\n");
}

/**
 * @brief   设置运动速度
 * @param   vx  前进速度 (-1000 ~ +1000)
 * @param   vy  横移速度 (-1000 ~ +1000)
 * @param   wz  旋转速度 (-1000 ~ +1000)
 */
void mecanum_set_velocity(int16 vx, int16 vy, int16 wz) {
    // 限幅
    vx = LIMIT(vx, -SPEED_MAX, SPEED_MAX);
    vy = LIMIT(vy, -SPEED_MAX, SPEED_MAX);
    wz = LIMIT(wz, -SPEED_MAX, SPEED_MAX);
    
    // 保存当前速度
    current_velocity.vx = vx;
    current_velocity.vy = vy;
    current_velocity.wz = wz;
    
    // 麦轮速度分解
    // 左前轮: +vx +vy +wz
    // 右前轮: +vx -vy -wz
    // 左后轮: +vx -vy +wz
    // 右后轮: +vx +vy -wz
    int16 speed_fl = vx + vy + wz;
    int16 speed_fr = vx - vy - wz;
    int16 speed_rl = vx - vy + wz;
    int16 speed_rr = vx + vy - wz;
    
    // 归一化 (防止超过最大值)
    int16 max_val = ABS(speed_fl);
    if (ABS(speed_fr) > max_val) max_val = ABS(speed_fr);
    if (ABS(speed_rl) > max_val) max_val = ABS(speed_rl);
    if (ABS(speed_rr) > max_val) max_val = ABS(speed_rr);
    
    if (max_val > SPEED_MAX) {
        speed_fl = (int16)((int32)speed_fl * SPEED_MAX / max_val);
        speed_fr = (int16)((int32)speed_fr * SPEED_MAX / max_val);
        speed_rl = (int16)((int32)speed_rl * SPEED_MAX / max_val);
        speed_rr = (int16)((int32)speed_rr * SPEED_MAX / max_val);
    }
    
    // 设置目标速度
    target_speed[MOTOR_FL] = speed_fl;
    target_speed[MOTOR_FR] = speed_fr;
    target_speed[MOTOR_RL] = speed_rl;
    target_speed[MOTOR_RR] = speed_rr;
}

/**
 * @brief   按方向移动
 */
void mecanum_move(move_direction_e dir, int16 speed) {
    speed = LIMIT(speed, 0, SPEED_MAX);
    
    switch(dir) {
        case MOVE_STOP:
            mecanum_set_velocity(0, 0, 0);
            break;
        case MOVE_FORWARD:
            mecanum_set_velocity(speed, 0, 0);
            break;
        case MOVE_BACKWARD:
            mecanum_set_velocity(-speed, 0, 0);
            break;
        case MOVE_LEFT:
            mecanum_set_velocity(0, speed, 0);
            break;
        case MOVE_RIGHT:
            mecanum_set_velocity(0, -speed, 0);
            break;
        case MOVE_LEFT_FORWARD:
            mecanum_set_velocity(speed, speed, 0);
            break;
        case MOVE_RIGHT_FORWARD:
            mecanum_set_velocity(speed, -speed, 0);
            break;
        case MOVE_LEFT_BACKWARD:
            mecanum_set_velocity(-speed, speed, 0);
            break;
        case MOVE_RIGHT_BACKWARD:
            mecanum_set_velocity(-speed, -speed, 0);
            break;
        case ROTATE_LEFT:
            mecanum_set_velocity(0, 0, speed);
            break;
        case ROTATE_RIGHT:
            mecanum_set_velocity(0, 0, -speed);
            break;
        default:
            mecanum_stop();
            break;
    }
}

/**
 * @brief   停止
 */
void mecanum_stop(void) {
    current_velocity.vx = 0;
    current_velocity.vy = 0;
    current_velocity.wz = 0;
    
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        target_speed[i] = 0;
    }
    
    motor_stop_all();
}

/**
 * @brief   速度环PID控制
 * @note    在定时器中断中调用，建议周期10ms
 */
void mecanum_pid_control(void) {
    // 更新编码器速度
    encoder_update_speed();
    
    // 对每个电机进行PID控制
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        // 获取当前速度
        current_speed[i] = encoder_get_speed(i);
        
        // PID计算
        float output = pid_calc(&motor_pid[i], target_speed[i], current_speed[i]);
        
        // 输出限幅
        int16 pwm_output = (int16)LIMIT(output, -PWM_DUTY_MAX, PWM_DUTY_MAX);
        
        // 设置电机
        motor_set_speed(i, pwm_output);
    }
}

/**
 * @brief   设置PID参数
 */
void mecanum_set_pid(float kp, float ki, float kd) {
    for (uint8 i = 0; i < MOTOR_COUNT; i++) {
        motor_pid[i].kp = kp;
        motor_pid[i].ki = ki;
        motor_pid[i].kd = kd;
    }
    DEBUG_PRINTF("[MECANUM] PID set: Kp=%.2f Ki=%.2f Kd=%.2f\r\n", kp, ki, kd);
}

/**
 * @brief   获取当前轮速
 */
int16 mecanum_get_wheel_speed(uint8 motor_id) {
    if (motor_id >= MOTOR_COUNT) return 0;
    return current_speed[motor_id];
}

/**
 * @brief   获取编码器里程
 */
int32 mecanum_get_distance(void) {
    // 返回左前轮的累计脉冲数作为里程参考
    return encoder_get_total(MOTOR_FL);
}