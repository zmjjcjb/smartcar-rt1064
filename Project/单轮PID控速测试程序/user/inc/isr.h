/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library
* Copyright (c) 2022 SEEKFREE
*
* 文件名称          isr
* 修改记录
* 日期              作者              备注
* 2022-09-21        SeekFree           first version
* 2026-06-20        Claude Code        minimal: direct GPIO+PWM motor test
* 2026-06-21        Claude Code        add uart_protocol_rx_handler declaration
* 2026-07-04        Claude Code        add imu660ra_driver_pit_handler declaration
* 2026-07-04        Claude Code        add imu660ra_yaw_update declaration
* 2026-07-05        Claude Code        add icm42688_driver_pit_handler declaration
********************************************************************************************************************/

#ifndef _isr_h
#define _isr_h

/* 串口协议模块: 接收中断处理 (在 isr.c 的 LPUART1_IRQHandler 中调用) */
extern void uart_protocol_rx_handler(void);

/* IMU660RA 驱动模块: PIT 定时读取处理 (在 isr.c 的 PIT_IRQHandler 中调用) */
extern void imu660ra_driver_pit_handler(void);

/* IMU660RA 偏航角模块: 零偏校准 + FIFO滤波 + 死区 + 积分 (在 PIT_IRQHandler 中调用) */
extern void imu660ra_yaw_update(void);

/* ICM42688 驱动模块: PIT 定时读取处理 (在 isr.c 的 PIT_IRQHandler 中调用, PIT_CH1) */
extern void icm42688_driver_pit_handler(void);

/* PID 速度控制模块: 4路编码器反馈+PID计算+PWM输出 (在 PIT_IRQHandler 中调用, PIT_CH2) */
extern void pid_speed_control_update(void);

/* 编码器距离累计模块: 4路odometry距离累加 (在 PIT_IRQHandler 中调用, PIT_CH2) */
extern void encoder_distance_update(void);

#endif
