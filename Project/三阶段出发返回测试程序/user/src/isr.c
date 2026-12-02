/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library （RT1064DVL6A 开源库）一个基于官方 SDK 接口的二次开发开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 文件名称          isr
* 修改记录
* 日期              作者               备注
* 2022-09-21        SeekFree            first version
* 2026-06-20        Claude Code         minimal: motor test uses direct GPIO+PWM, no ISR needed
* 2026-06-21        Claude Code         LPUART3 calls uart_protocol_rx_handler
* 2026-07-04        Claude Code         PIT_CH0 calls imu660ra_driver_pit_handler
* 2026-07-04        Claude Code         PIT_CH0 calls imu660ra_yaw_update
* 2026-07-05        Claude Code         PIT_CH1 calls icm42688_driver_pit_handler
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "zf_common_debug.h"
#include "isr.h"
#include "uart_protocol.h"
#include "vision_map.h"
#include "vision_identify.h"
#include "imu660ra_driver.h"
#include "imu660ra_yaw.h"
#include "pid_speed_control.h"


void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();
    __DSB();
}

void PIT_IRQHandler(void)
{
    /* IMU660RA 定时读取 (CH0): 加速度+陀螺仪 → 偏航角积分 */
    if(pit_flag_get(PIT_CH0))
    {
        imu660ra_driver_pit_handler();
        imu660ra_yaw_update();
        pit_flag_clear(PIT_CH0);
    }

  

    if(pit_flag_get(PIT_CH2))
    {
        motion_control_update();//先计算各个轮子需要的速度
				pid_speed_control_update();//再PID控速执行
        encoder_distance_update();
        motion_control_turn_stuck_check();  /* 转向卡死检测: 满足条件时重发目标 */
        pit_flag_clear(PIT_CH2);
    }

    if(pit_flag_get(PIT_CH3))
    {
        pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

void LPUART1_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        /* 左摄 OpenART 地图 UART (vision_map, 9600) */
        vision_map_rx_handler();
    }

    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);
}

void LPUART2_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART2))
    {
        /* PC 调试串口 (uart_protocol, 115200) */
        uart_protocol_rx_handler();
    }

    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag);
}

void LPUART3_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART3))
    {
    }

    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag);
}

void LPUART4_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        /* 右摄 OpenART 图案识别 UART (vision_identify, 9600) */
        vision_identify_rx_handler();
    }

    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);
}

void LPUART5_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        camera_uart_handler();
    }

    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag);
}

void LPUART6_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART6))
    {
    }

    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag);
}


void LPUART8_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        wireless_module_uart_handler();
    }

    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);
}


void GPIO1_Combined_0_15_IRQHandler(void)
{
    if(exti_flag_get(B0))
    {
        exti_flag_clear(B0);
    }
}


void GPIO1_Combined_16_31_IRQHandler(void)
{
    wireless_module_spi_handler();
    if(exti_flag_get(B16))
    {
        exti_flag_clear(B16);
    }
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    flexio_camera_vsync_handler();
    if(exti_flag_get(C0))
    {
        exti_flag_clear(C0);
    }
}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    tof_module_exti_handler();
    if(exti_flag_get(C16))
    {
        exti_flag_clear(C16);
    }
}


void GPIO3_Combined_0_15_IRQHandler(void)
{
    if(exti_flag_get(IMU660RC_INT2_PIN))
    {
        imu660rc_callback();
        exti_flag_clear(IMU660RC_INT2_PIN);
    }
    if(exti_flag_get(D4))
    {
        exti_flag_clear(D4);
    }
}

