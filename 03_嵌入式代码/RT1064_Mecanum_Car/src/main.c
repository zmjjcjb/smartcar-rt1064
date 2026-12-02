/**
 * @file    main.c
 * @brief   麦轮智能车主程序
 * @note    RT1064平台 - 逐飞库
 */

#include "common.h"
#include "motor.h"
#include "encoder.h"
#include "mecanum.h"

// ============================================
// 定时器配置
// ============================================
#define PID_TIMER_MS        10          // PID控制周期 (ms)
#define DEBUG_TIMER_MS      100         // 调试输出周期 (ms)

// ============================================
// 全局变量
// ============================================
static uint32 sys_tick = 0;             // 系统滴答计数
static uint8 pid_flag = 0;              // PID控制标志
static uint8 debug_flag = 0;            // 调试输出标志

// ============================================
// 定时器回调函数 (1ms中断)
// ============================================
void pit_callback(void) {
    sys_tick++;
    
    // PID控制周期
    if (sys_tick % PID_TIMER_MS == 0) {
        pid_flag = 1;
    }
    
    // 调试输出周期
    if (sys_tick % DEBUG_TIMER_MS == 0) {
        debug_flag = 1;
    }
}

// ============================================
// 系统初始化
// ============================================
void system_init(void) {
    // 系统时钟初始化
    clock_init();
    
    // 滴答定时器初始化
    systick_init();
    
    // 调试串口初始化
    uart_init(DEBUG_UART, DEBUG_BAUDRATE);
    
    // 初始化PIT定时器 (1ms中断)
    pit_init();
    pit_set_callback(pit_callback);
    pit_start(1);  // 1ms周期
    
    DEBUG_PRINTF("\r\n========================================\r\n");
    DEBUG_PRINTF("  RT1064 Mecanum Car - Smart Car Project\r\n");
    DEBUG_PRINTF("========================================\r\n");
    DEBUG_PRINTF("[SYS] Clock: %dMHz\r\n", SYS_CLOCK / 1000000);
    DEBUG_PRINTF("[SYS] PID Period: %dms\r\n", PID_TIMER_MS);
    DEBUG_PRINTF("[SYS] Debug Period: %dms\r\n", DEBUG_TIMER_MS);
    DEBUG_PRINTF("========================================\r\n\r\n");
}

// ============================================
// 测试函数: 单电机测试
// ============================================
void test_single_motor(void) {
    DEBUG_PRINTF("\r\n[TEST] Single Motor Test\r\n");
    
    // 测试左前轮
    DEBUG_PRINTF("[TEST] Motor FL: Forward 300\r\n");
    motor_set_speed(MOTOR_FL, 300);
    systick_delay_ms(1000);
    
    DEBUG_PRINTF("[TEST] Motor FL: Stop\r\n");
    motor_set_speed(MOTOR_FL, 0);
    systick_delay_ms(500);
    
    DEBUG_PRINTF("[TEST] Motor FL: Backward 300\r\n");
    motor_set_speed(MOTOR_FL, -300);
    systick_delay_ms(1000);
    
    motor_stop_all();
    DEBUG_PRINTF("[TEST] Single Motor Test Done\r\n\r\n");
}

// ============================================
// 测试函数: 编码器测试
// ============================================
void test_encoder(void) {
    DEBUG_PRINTF("\r\n[TEST] Encoder Test\r\n");
    
    // 清除编码器
    encoder_clear_all();
    
    // 电机低速转动
    DEBUG_PRINTF("[TEST] Motor FL: Forward 200\r\n");
    motor_set_speed(MOTOR_FL, 200);
    systick_delay_ms(1000);
    
    // 读取编码器
    int16 count = encoder_get_count(MOTOR_FL);
    DEBUG_PRINTF("[TEST] Encoder FL Count: %d\r\n", count);
    
    motor_stop_all();
    DEBUG_PRINTF("[TEST] Encoder Test Done\r\n\r\n");
}

// ============================================
// 测试函数: 麦轮前进测试
// ============================================
void test_mecanum_forward(void) {
    DEBUG_PRINTF("\r\n[TEST] Mecanum Forward Test\r\n");
    
    // 清除编码器
    encoder_clear_all();
    
    // 前进
    DEBUG_PRINTF("[TEST] Forward speed: 300\r\n");
    mecanum_move(MOVE_FORWARD, 300);
    
    // 运行2秒
    systick_delay_ms(2000);
    
    // 停止
    mecanum_stop();
    
    // 读取编码器里程
    int32 distance = mecanum_get_distance();
    DEBUG_PRINTF("[TEST] Distance: %d pulses\r\n", distance);
    
    DEBUG_PRINTF("[TEST] Mecanum Forward Test Done\r\n\r\n");
}

// ============================================
// 测试函数: 全向移动测试
// ============================================
void test_mecanum_all(void) {
    DEBUG_PRINTF("\r\n[TEST] Mecanum All Direction Test\r\n");
    
    int16 test_speed = 300;
    int16 test_time = 1500;
    
    // 前进
    DEBUG_PRINTF("[TEST] Forward\r\n");
    mecanum_move(MOVE_FORWARD, test_speed);
    systick_delay_ms(test_time);
    
    // 后退
    DEBUG_PRINTF("[TEST] Backward\r\n");
    mecanum_move(MOVE_BACKWARD, test_speed);
    systick_delay_ms(test_time);
    
    // 左平移
    DEBUG_PRINTF("[TEST] Left\r\n");
    mecanum_move(MOVE_LEFT, test_speed);
    systick_delay_ms(test_time);
    
    // 右平移
    DEBUG_PRINTF("[TEST] Right\r\n");
    mecanum_move(MOVE_RIGHT, test_speed);
    systick_delay_ms(test_time);
    
    // 左旋转
    DEBUG_PRINTF("[TEST] Rotate Left\r\n");
    mecanum_move(ROTATE_LEFT, test_speed);
    systick_delay_ms(test_time);
    
    // 右旋转
    DEBUG_PRINTF("[TEST] Rotate Right\r\n");
    mecanum_move(ROTATE_RIGHT, test_speed);
    systick_delay_ms(test_time);
    
    // 停止
    mecanum_stop();
    
    DEBUG_PRINTF("[TEST] Mecanum All Direction Test Done\r\n\r\n");
}

// ============================================
// 主函数
// ============================================
int main(void) {
    // 系统初始化
    system_init();
    
    // 初始化麦轮控制
    mecanum_init();
    
    // 等待系统稳定
    systick_delay_ms(100);
    
    DEBUG_PRINTF("[MAIN] System Ready!\r\n");
    DEBUG_PRINTF("[MAIN] Press any key to start test...\r\n");
    
    // 等待串口输入
    uart_getchar(DEBUG_UART);
    
    // 测试序列
    // test_single_motor();      // 单电机测试
    // test_encoder();           // 编码器测试
    // test_mecanum_forward();   // 前进测试
    // test_mecanum_all();       // 全向测试
    
    // 主循环
    while(1) {
        // PID控制标志
        if (pid_flag) {
            pid_flag = 0;
            mecanum_pid_control();
        }
        
        // 调试输出标志
        if (debug_flag) {
            debug_flag = 0;
            
            // 输出编码器速度
            DEBUG_PRINTF("FL:%4d FR:%4d RL:%4d RR:%4d\r\n",
                mecanum_get_wheel_speed(MOTOR_FL),
                mecanum_get_wheel_speed(MOTOR_FR),
                mecanum_get_wheel_speed(MOTOR_RL),
                mecanum_get_wheel_speed(MOTOR_RR)
            );
        }
        
        // 串口命令处理 (可扩展)
        if (uart_query(DEBUG_UART)) {
            uint8 cmd = uart_getchar(DEBUG_UART);
            
            switch(cmd) {
                case 'w':  // 前进
                    mecanum_move(MOVE_FORWARD, 300);
                    DEBUG_PRINTF("[CMD] Forward\r\n");
                    break;
                case 's':  // 后退
                    mecanum_move(MOVE_BACKWARD, 300);
                    DEBUG_PRINTF("[CMD] Backward\r\n");
                    break;
                case 'a':  // 左平移
                    mecanum_move(MOVE_LEFT, 300);
                    DEBUG_PRINTF("[CMD] Left\r\n");
                    break;
                case 'd':  // 右平移
                    mecanum_move(MOVE_RIGHT, 300);
                    DEBUG_PRINTF("[CMD] Right\r\n");
                    break;
                case 'q':  // 左旋转
                    mecanum_move(ROTATE_LEFT, 300);
                    DEBUG_PRINTF("[CMD] Rotate Left\r\n");
                    break;
                case 'e':  // 右旋转
                    mecanum_move(ROTATE_RIGHT, 300);
                    DEBUG_PRINTF("[CMD] Rotate Right\r\n");
                    break;
                case ' ':  // 停止
                    mecanum_stop();
                    DEBUG_PRINTF("[CMD] Stop\r\n");
                    break;
                default:
                    break;
            }
        }
    }
}