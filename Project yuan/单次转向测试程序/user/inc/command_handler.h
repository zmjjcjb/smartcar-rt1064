/*********************************************************************************************************************
 * 文件名称          command_handler
 * 功能描述          串口指令解析与分发模块 — 解析 UART 协议并调用 chassis_control 接口
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 *
 * === 支持的指令 ===
 *
 *   运动控制:
 *     go:<dist_mm>          直线行驶指定距离
 *     turn:<angle_deg>      原地旋转指定角度
 *     move:<vx>,<vy>,<w>    连续麦轮运动
 *     stop                  紧急停止
 *     reset                 清零编码器 + 偏航归零
 *     target:<s1~s4>        手动直驱4路目标速度
 *
 *   PID 参数:
 *     P:<kp> / I:<ki> / D:<kd> / F:<kf>
 *
 *   外环增益:
 *     distkp:<kp> / yawkp:<kp> / turnkp:<kp>
 *     maxspd:<mm_s>
 *
 *   自动调参:
 *     tune:<motor> / tune-stop
 *
 *   查询:
 *     status
 *
 * === 使用示例 ===
 *
 *   // main.c 中:
 *   command_handler_init();
 *   while(1) {
 *       command_handler_poll();
 *       // ...
 *   }
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version
 ********************************************************************************************************************/

#ifndef _command_handler_h_
#define _command_handler_h_

#include "zf_common_headfile.h"

/**
 * @brief  初始化指令处理器 (目前为空, 预留)
 */
void command_handler_init(void);

/**
 * @brief  指令轮询: 检查 UART 新数据 → 解析 → 调用 chassis_control
 * @note   主循环中每 10ms 调用一次
 */
void command_handler_poll(void);

#endif /* _command_handler_h_ */
