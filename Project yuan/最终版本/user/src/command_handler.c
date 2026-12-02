/*********************************************************************************************************************
 * 文件名称          command_handler
 * 功能描述          串口指令解析与分发模块 实现文件
 *
 * 所有指令通过 uart_protocol 模块接收, 解析后调用 chassis_control 对应接口
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version
 ********************************************************************************************************************/

#include "command_handler.h"
#include "chassis_control.h"

/*============================================================================
 * 公共 API
 *============================================================================*/

void command_handler_init(void)
{
    /* 预留: 未来可在此添加指令历史、命令队列等 */
}

/**
 * @brief  解析一条指令并分发到 chassis_control
 *
 * 指令格式: "prefix:ch0,ch1,...,chN\n"
 * 例如: "go:500\n"      → prefix="go",    channels[0]=500
 *       "move:300,0,0\n" → prefix="move",  channels[0]=300, [1]=0, [2]=0
 *       "P:0.5\n"        → prefix="P",     channels[0]=0.5
 */
void command_handler_poll(void)
{
    uart_protocol_poll();

    const uart_protocol_data_t *data = uart_protocol_get_data();
    if (!data->new_data)
        return;

    const char *prefix = (const char *)data->prefix;
    uint8   nchan = data->channel_count;
    float   ch0   = (nchan >= 1) ? data->channels[0] : 0.0f;
    float   ch1   = (nchan >= 2) ? data->channels[1] : 0.0f;
    float   ch2   = (nchan >= 3) ? data->channels[2] : 0.0f;
    float   ch3   = (nchan >= 4) ? data->channels[3] : 0.0f;

    /* ========================================================================
     * 运动控制
     * ====================================================================== */

    if (strcmp(prefix, "go") == 0 && nchan >= 1)
    {
        chassis_control_go(ch0);
    }
    else if (strcmp(prefix, "turn") == 0 && nchan >= 1)
    {
        chassis_control_turn(ch0);
    }
    else if (strcmp(prefix, "move") == 0 && nchan >= 3)
    {
        chassis_control_move(ch0, ch1, ch2);
    }
    else if (strcmp(prefix, "stop") == 0)
    {
        chassis_control_stop();
    }
    else if (strcmp(prefix, "reset") == 0)
    {
        chassis_control_reset();
    }
    else if (strcmp(prefix, "target") == 0 && nchan >= 4)
    {
        chassis_control_direct_target((int16)ch0, (int16)ch1, (int16)ch2, (int16)ch3);
    }
    else if (strcmp(prefix, "target") == 0 && nchan >= 1)
    {
        /* 兼容单参数: 4轮同速 */
        int16 s = (int16)ch0;
        chassis_control_direct_target(s, s, -s, -s);
    }

    /* ========================================================================
     * PID 参数
     * ====================================================================== */

    else if (strcmp(prefix, "P") == 0 && nchan >= 1)
    {
        chassis_control_set_pid_kp(ch0);
    }
    else if (strcmp(prefix, "I") == 0 && nchan >= 1)
    {
        chassis_control_set_pid_ki(ch0);
    }
    else if (strcmp(prefix, "D") == 0 && nchan >= 1)
    {
        chassis_control_set_pid_kd(ch0);
    }
    else if (strcmp(prefix, "F") == 0 && nchan >= 1)
    {
        chassis_control_set_pid_kf(ch0);
    }

    /* ========================================================================
     * 外环增益
     * ====================================================================== */

    else if (strcmp(prefix, "distkp") == 0 && nchan >= 1)
    {
        chassis_control_set_dist_kp(ch0);
    }
    else if (strcmp(prefix, "yawkp") == 0 && nchan >= 1)
    {
        chassis_control_set_yaw_kp(ch0);
    }
    else if (strcmp(prefix, "turnkp") == 0 && nchan >= 1)
    {
        chassis_control_set_turn_kp(ch0);
    }
    else if (strcmp(prefix, "maxspd") == 0 && nchan >= 1)
    {
        chassis_control_set_max_speed(ch0);
    }

    /* ========================================================================
     * 自动调参
     * ====================================================================== */

    else if (strcmp(prefix, "tune") == 0 && nchan >= 1)
    {
        chassis_control_start_autotune((uint8)ch0);
    }
    else if (strcmp(prefix, "tune-stop") == 0)
    {
        chassis_control_stop_autotune();
    }

    /* ========================================================================
     * 状态查询
     * ====================================================================== */

    else if (strcmp(prefix, "status") == 0)
    {
        chassis_control_print_status();
    }

    /* ---- 未知指令: 静默忽略 ---- */

    uart_protocol_consume();
}
