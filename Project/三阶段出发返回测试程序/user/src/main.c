/*********************************************************************************************************************
 * 文件名称          main
 * 功能描述          四个按键均执行三次发车区往返测试
 ********************************************************************************************************************/

#include "zf_common_headfile.h"

#define LED_PIN                 (B9)
#define TEST_DISTANCE_MM        (600.0f)
#define MOVE_TIMEOUT_MS         (20000U)
#define DIRECTION_PAUSE_MS      (500U)
#define HOME_PAUSE_MS           (3000U)
#define TEST_REPEAT_COUNT       (3U)

static uint8 run_move(float distance_mm)
{
    uint32 elapsed_ms = 0;
    uint8 ret = motion_control_go_xy(distance_mm, 0.0f);

    if (ret != 0)
    {
        uart_protocol_printf("[TEST] go %.0f mm start failed: %d\r\n", distance_mm, ret);
        motion_control_stop();
        return 1;
    }

    system_delay_ms(20);
    while (elapsed_ms < MOVE_TIMEOUT_MS)
    {
        if (motion_control_is_done())
        {
            motion_control_stop();
            system_delay_ms(DIRECTION_PAUSE_MS);
            return 0;
        }
        system_delay_ms(10);
        elapsed_ms += 10;
    }

    motion_control_stop();
    uart_protocol_printf("[TEST] go %.0f mm timeout\r\n", distance_mm);
    return 1;
}

static void run_three_round_trips(uint8 key_number)
{
    uint8 round;

    if (!motion_control_imu_available())
    {
        uart_protocol_printf("[KEY%d] IMU unavailable, test aborted\r\n", key_number);
        return;
    }

    uart_protocol_printf("[KEY%d] start 3 round trips\r\n", key_number);
    for (round = 0; round < TEST_REPEAT_COUNT; round++)
    {
        uart_protocol_printf("[TEST] round %d: UP 3 cells\r\n", round + 1);
        if (run_move(TEST_DISTANCE_MM) != 0)
            return;

        uart_protocol_printf("[TEST] round %d: DOWN 3 cells\r\n", round + 1);
        if (run_move(-TEST_DISTANCE_MM) != 0)
            return;

        uart_protocol_printf("[TEST] round %d: home, pause %dms\r\n",
                             round + 1, HOME_PAUSE_MS);
        system_delay_ms(HOME_PAUSE_MS);
    }

    uart_protocol_printf("[KEY%d] 3 round trips done\r\n", key_number);
}

int main(void)
{
    uint8 imu_warn;

    clock_init(SYSTEM_CLOCK_600M);
    gpio_init(LED_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    key_init(10);
    uart_protocol_init();

    system_delay_ms(300);
    imu_warn = motion_control_init();
    interrupt_global_enable(0);
    pid_enabled = true;

    if (imu_warn & 1)
    {
        uart_protocol_printf("[MAIN] IMU failed, keys disabled\r\n");
    }
    else
    {
        gpio_set_level(LED_PIN, GPIO_HIGH);
        uart_protocol_printf("[MAIN] ready: KEY1/2/3/4 all run 3 round trips\r\n");
    }

    while (1)
    {
        key_scanner();

        if (key_get_state(KEY_1) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_1);
            run_three_round_trips(1);
        }
        else if (key_get_state(KEY_2) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_2);
            run_three_round_trips(2);
        }
        else if (key_get_state(KEY_3) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_3);
            run_three_round_trips(3);
        }
        else if (key_get_state(KEY_4) == KEY_SHORT_PRESS)
        {
            key_clear_state(KEY_4);
            run_three_round_trips(4);
        }

        system_delay_ms(10);
    }
}
