/*********************************************************************************************************************
 * 文件名称          main
 * 功能描述          智能车 PID 速度闭环控制 + 自动调参
 *
 * 串口协议:
 *   接收 (PC→MCU):
 *     target:<speed>           设置 4 路目标速度, 首次收到时使能 PID
 *     tune:<motor>             启动电机 <1~4> 的自动调参 (单电机步阶响应法)
 *     stop / tune-stop         停止当前调参, 电机制动
 *     pidset:<kp>,<ki>,<kd>,<kf>  手动设置 PID 参数 (4路统一)
 *
 *   发送 (MCU→PC):
 *     speed:ch0,ch1,ch2,ch3\n  4 路编码器当前速度 (脉冲/10ms)
 *     [TUNE] ...               调参进度/结果 (详见 pid_autotune.h)
 *
 * 控制架构:
 *   PIT_CH2 (10ms ISR) → pid_speed_control_update() → pid_autotune_collect_sample()
 *     读取4路编码器 → 差分计算速度 → PID+前馈 → 更新 PWM → 采集调参样本
 *   主循环 → 串口轮询 + 遥测发送 + 调参状态机
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-06        Claude Code        v1: 串口协议 + PID 控制
 * 2026-07-07        Claude Code        v2: 硬件诊断 + 收到target后才使能PID
 * 2026-07-07        Claude Code        v3: 集成 PID 自动调参模块 (单电机步阶响应法)
 ********************************************************************************************************************/

#include "zf_common_headfile.h"

#define LED_PIN             (B9)
#define TELEM_TICK_MAX      (5)     /* 遥测间隔: 5×10ms = 50ms */

/* ---- 开机硬件诊断: 每个电机短时间输出 PWM 确认接线正常 ---- */
#define DIAG_DUTY           (30)    /* 诊断占空比 30% */
#define DIAG_DELAY_MS       (500)   /* 每个电机转 500ms */

int main(void)
{
		int16_t target=0;
	//测试
							int16_t spd0, spd1, spd2, spd3;
              int16_t tgt0, tgt1, tgt2, tgt3;
              uint32_t primask = __get_PRIMASK();
              __disable_irq();
              spd0 = motor[0].current_speed;
              spd1 = motor[1].current_speed;
              spd2 = motor[2].current_speed;
              spd3 = motor[3].current_speed;
              tgt0 = motor[0].target_speed;
              tgt1 = motor[1].target_speed;
              tgt2 = motor[2].target_speed;
              tgt3 = motor[3].target_speed;
              __set_PRIMASK(primask);
	//测试
		uint8_t tick = 0;//串口计时、数器
		
	
		//速度角度
		int16_t vx = 0;
		int16_t vy = 0;
		int16_t omega = 0;
	
	//电机调参
		uint8_t motor_pid_num=3;
	
		/* 定义串口接收缓冲区 */
		char uart_rx_buf[64];
		uint8_t uart_rx_index = 0;

    /* ---- 时钟 ---- */
    clock_init(SYSTEM_CLOCK_600M);

    /* ---- LED ---- */
    gpio_init(LED_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    for (uint8 i = 0; i < 3; i++)
    {
        gpio_set_level(LED_PIN, GPIO_HIGH);
        system_delay_ms(150);
        gpio_set_level(LED_PIN, GPIO_LOW);
        system_delay_ms(150);
    }

    /* ---- 串口协议 (中断+FIFO, 115200bps) ---- */
    uart_protocol_init();

    /* ---- DRV8701E 电源稳定 ---- */
    system_delay_ms(300);

		//运动控制 包含pid_speed_control();imu_init();
		motion_control_init();
		

    /* ---- 开启全局中断 ---- */
    interrupt_global_enable(0);

    /* ---- 初始状态: PID 待机 (收到 target 命令后才使能) ---- */
    pid_enabled = true; //注意顺序
		

  // **************************** 主循环 ****************************
    while(1)
    {
        /* ---- 1. 串口轮询解析 (底层处理 FIFO、分割换行并提取浮点数) ---- */
        uart_protocol_poll();

        /* ---- 2. 提取并处理指令 ---- */
        const uart_protocol_data_t *data = uart_protocol_get_data();
        if (data->new_data)
        {
            if (strcmp((const char *)data->prefix, "target") == 0 && data->channel_count >= 1)
            {
                // 必须用 channels[0]！因为这是你发送的指令里的第 1 个数字
//                target = (int16_t)data->channels[0];
//                
//                // 把读到的数字，下发给 2 号通道（即电机 1）
//                pid_speed_control_set_target(target, target, target, target);
//                pid_enabled = true; 
            }
            else if (strcmp((const char *)data->prefix, "P") == 0 && data->channel_count >= 1)
            {
                vx = data->channels[0]; // 赋给电机 1，但数据来源依然是 channels[0]
            }
            else if (strcmp((const char *)data->prefix, "I") == 0 && data->channel_count >= 1)
            {
                vy = data->channels[0];
            }
            else if (strcmp((const char *)data->prefix, "D") == 0 && data->channel_count >= 1)
            {
                omega = data->channels[0];
            }
            
            uart_protocol_consume();
        }

        /* ---- 3. 定时遥测发送 (50ms) ---- */
        system_delay_ms(10);
        if (++tick >= TELEM_TICK_MAX)
        {
            tick = 0;
            
            /* 临界区保护：防止在读取 16 位速度时被中断打断，造成数据撕裂 */
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            //nowspeed = motor[motor_pid_num].current_speed;
					
              spd0 = motor[0].current_speed;
              spd1 = motor[1].current_speed;
              spd2 = motor[2].current_speed;
              spd3 = motor[3].current_speed;
              tgt0 = motor[0].target_speed;
              tgt1 = motor[1].target_speed;
              tgt2 = motor[2].target_speed;
              tgt3 = motor[3].target_speed;
              __set_PRIMASK(primask);
					
            __set_PRIMASK(primask);

            /* 向上位机发送实时数据 
             * 【VOFA+ 绘图极简格式】：去掉了前缀字母，直接发 "速度,目标值\n"
             * 这样在 FireWater 或 RawData 引擎下绝不会解析错位
             */
            //uart_protocol_printf("%f,%d,%d,%d\n", imu660ra_yaw_angle,vx,vy,omega);
					uart_protocol_printf("S:%d,%d,%d,%d|T:%d,%d,%d,%d|V:%d,%d,%f\n",
                                   spd0, spd1, spd2, spd3,
                                   tgt0, tgt1, tgt2, tgt3,
                                   vx, vy, imu660ra_yaw_angle);
					
        }
				motion_control_move(vx, vy, omega);
    }
}
