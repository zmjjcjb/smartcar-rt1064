/*********************************************************************************************************************
 * 文件名称          main
 * 功能描述          两个后轮驱动板固定输出约 5V
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "pid_speed_control.h"

#define REAR_PWM_DUTY              (4350U)  /* 43.50%，根据 4.67V 和 5.20V 两次实测线性校准 */

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);

    /* 两个后轮使用相同 PH 电平，按两次实测电压校准为 43.50% PWM。 */
    gpio_init(MOTOR3_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR4_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR3_PWM, PWM_FREQ, REAR_PWM_DUTY);
    pwm_init(MOTOR4_PWM, PWM_FREQ, REAR_PWM_DUTY);

    while (1)
    {
    }
}
