/*********************************************************************************************************************
 * RT1064DVL6A Opensource Library - User Module
 * Copyright (c) 2022 SEEKFREE
 *
 * 文件名称          imu660ra_driver
 * 功能描述          IMU660RA 陀螺仪+加速度计驱动封装
 *                  内置滤波已使能 (via imu660ra_config_file + 数字滤波器寄存器)
 *
 * 滤波说明:
 *   imu660ra_init() 自动加载 imu660ra_config_file[8192] 配置数据到 IMU 内部,
 *   并设置 ACC_CONF=0xA7 (抗混叠滤波, 50Hz 带宽) 和 GYR_CONF=0xA9 (抗混叠滤波, 200Hz 带宽),
 *   这些就是 IMU660RA 自带的硬件滤波, 无需额外软件滤波.
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 开发环境          MDK 5.33
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-04        Claude Code        first version
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "imu660ra_driver.h"

/*============================================================================
 * 内部状态
 *============================================================================*/

/** @brief 驱动初始化完成标志: 0=未初始化, 1=已初始化 */
static uint8 driver_initialized = 0;

/*============================================================================
 * 公开函数
 *============================================================================*/

/**
 * @brief  初始化 IMU660RA 并启动 PIT 定时读取
 *
 * @note   初始化流程:
 *         1. SPI 诊断: 手动读取 WHOAMI 确认芯片型号
 *         2. 调用库函数 imu660ra_init() 进行硬件初始化和滤波配置加载
 *         3. 失败时重试 (最多 10 次, 约 2 秒)
 *         4. 成功后启动 PIT 定时器
 *
 *         IMU660RA WHOAMI = 0x24
 *         ICM42688 WHOAMI = 0x47  (如果读到这个值说明板子上焊的是 ICM42688)
 */
uint8 imu660ra_driver_init(void)
{
    uint8 retry = 0;
    uint8 whoami = 0;

    /*========================================================================
     * 阶段 0: I2C 探测 — 验证芯片是否活着 (IMU660RA 模块默认可能是 I2C 模式)
     *========================================================================*/
    uart_protocol_printf("[IMU660RA] --- I2C Probe (chip alive check) ---\r\n");
    {
        soft_iic_info_struct iic;
        uint8 i2c_whoami;
        uint8 i;

        /* 尝试两个 I2C 地址: 0x68 (SA0=0) 和 0x69 (SA0=1) */
        static const uint8 i2c_addrs[] = { 0x68, 0x69 };
        i2c_whoami = 0x00;

        for (i = 0; i < 2; i++)
        {
            /* 先拉低 CS (某些芯片需要 CS 低才能进入正确模式) */
            gpio_init(IMU660RA_CS_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);

            soft_iic_init(&iic, i2c_addrs[i], 100, C23, C22);
            i2c_whoami = soft_iic_read_8bit_register(&iic, 0x00);

            uart_protocol_printf("[IMU660RA] I2C addr=0x%02X → WHOAMI=0x%02X\r\n",
                                 i2c_addrs[i], i2c_whoami);

            if (0x24 == i2c_whoami)
            {
                uart_protocol_printf("[IMU660RA] ✓ I2C OK! Chip=IMU660RA, mode=I2C\r\n");
                break;
            }
            else if (0x47 == i2c_whoami)
            {
                uart_protocol_printf("[IMU660RA] ✗ ICM42688 detected via I2C!\r\n");
                break;
            }
        }

        if (0x24 != i2c_whoami && 0x47 != i2c_whoami)
        {
            uart_protocol_printf("[IMU660RA] I2C no response either.\r\n");
            uart_protocol_printf("[IMU660RA] Check: VCC=3.3V? Module soldered correctly?\r\n");
        }
    }

    /*========================================================================
     * 阶段 1: SPI 诊断 — 多模式多速率探测
     *========================================================================*/

    /*
     * 测试: GPIO 基础验证 — CS 引脚能否正常拉高拉低
     */
    uart_protocol_printf("[IMU660RA] --- SPI Probe ---\r\n");
    gpio_init(IMU660RA_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_low(IMU660RA_CS_PIN);
    system_delay_ms(1);
    uart_protocol_printf("[IMU660RA] CS low  → C20 level should be ~0V\r\n");
    gpio_high(IMU660RA_CS_PIN);
    system_delay_ms(1);
    uart_protocol_printf("[IMU660RA] CS high → C20 level should be ~3.3V\r\n");

    /*
     * 测试 1~6: SPI 模式/速率组合
     */
    uart_protocol_printf("[IMU660RA] --- SPI Probe ---\r\n");

    {
        uint8 probe_mode;
        uint32 probe_speed;
        const char *probe_name;

        static const struct {
            uint8       mode;
            uint32      speed;
            const char *name;
        } probes[] = {
            { SPI_MODE0,   100 * 1000,       "MODE0 100kHz" },
            { SPI_MODE3,   100 * 1000,       "MODE3 100kHz" },
            { SPI_MODE0,   1 * 1000 * 1000,  "MODE0 1MHz"   },
            { SPI_MODE3,   1 * 1000 * 1000,  "MODE3 1MHz"   },
            { SPI_MODE0,  10 * 1000 * 1000,  "MODE0 10MHz"  },
            { SPI_MODE3,  10 * 1000 * 1000,  "MODE3 10MHz"  },
        };
        int p;

        for (p = 0; p < 6; p++)
        {
            probe_mode  = probes[p].mode;
            probe_speed = probes[p].speed;
            probe_name  = probes[p].name;

            spi_init(IMU660RA_SPI, probe_mode, probe_speed,
                     IMU660RA_SPC_PIN, IMU660RA_SDI_PIN,
                     IMU660RA_SDO_PIN, SPI_CS_NULL);
            gpio_init(IMU660RA_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

            {
                uint8 tmp[2] = {0, 0};
                IMU660RA_CS(0);
                spi_read_8bit_registers(IMU660RA_SPI,
                    IMU660RA_CHIP_ID | IMU660RA_SPI_R, tmp, 2);
                IMU660RA_CS(1);
                system_delay_ms(1);

                IMU660RA_CS(0);
                spi_read_8bit_registers(IMU660RA_SPI,
                    IMU660RA_CHIP_ID | IMU660RA_SPI_R, tmp, 2);
                IMU660RA_CS(1);
                whoami = tmp[1];
            }

            uart_protocol_printf("[IMU660RA] Probe %s → 0x%02X\r\n",
                                 probe_name, whoami);

            if (0x24 == whoami || 0x47 == whoami)
            {
                break;
            }
        }
    }

    /* 判断结果 */
    if (0x24 == whoami)
    {
        uart_protocol_printf("[IMU660RA] ✓ IMU660RA detected!\r\n");
    }
    else if (0x47 == whoami)
    {
        uart_protocol_printf("[IMU660RA] ✗ ICM42688 chip (expect 0x24)!\r\n");
        return 1;
    }
    else
    {
        uart_protocol_printf("\r\n");
        uart_protocol_printf("========================================\r\n");
        uart_protocol_printf("[IMU660RA] ALL probes returned 0x%02X!\r\n", whoami);
        uart_protocol_printf("[IMU660RA] SPI hardware might be OK, but\r\n");
        uart_protocol_printf("[IMU660RA] the IMU chip is NOT responding.\r\n");
        uart_protocol_printf("========================================\r\n");
        uart_protocol_printf("Please check with a multimeter:\r\n");
        uart_protocol_printf("  1. VCC pin = 3.3V (measure at IMU)\r\n");
        uart_protocol_printf("  2. GND ↔ MCU GND continuity\r\n");
        uart_protocol_printf("  3. CS(C20) toggles 0V↔3.3V?\r\n");
        uart_protocol_printf("  4. SCK(C23) ≈ 1.6V (idle, clock)\r\n");
        uart_protocol_printf("  5. MOSI(C22) ≈ 3.3V (idle)\r\n");
        uart_protocol_printf("  6. MISO(C21) ≈ ? (should NOT be 0V\r\n");
        uart_protocol_printf("     if chip is powered)\r\n");
        uart_protocol_printf("  7. Re-check: SDA↔MOSI, SAO↔MISO\r\n");
        uart_protocol_printf("     (not swapped!)\r\n");
        uart_protocol_printf("========================================\r\n");
        uart_protocol_printf("[IMU660RA] Skipping full init (no chip found).\r\n");
        return 1;   /* 芯片无响应, 跳过完整初始化 */
    }

    /*========================================================================
     * 阶段 1: 正式初始化 (imu660ra_init 会重新配置 SPI 为 10MHz)
     *========================================================================*/
    uart_protocol_printf("[IMU660RA] Starting full init (retry up to 10 times)...\r\n");

    while (retry < 10)
    {
        if (imu660ra_init())
        {
            retry++;
            if (retry < 10)
            {
                system_delay_ms(200);
            }
        }
        else
        {
            break;
        }
    }

    /* 超过重试次数上限, 初始化失败 */
    if (retry >= 10)
    {
        uart_protocol_printf("[IMU660RA] Init FAILED after %d attempts!\r\n", retry);
        return 1;
    }

    /* 启动 PIT 定时器, 周期读取 IMU 数据 */
    pit_ms_init(IMU660RA_DRIVER_PIT_CH, IMU660RA_DRIVER_PIT_PERIOD_MS);

    driver_initialized = 1;
    uart_protocol_printf("[IMU660RA] Init SUCCESS (PIT_CH0 @ %dms)\r\n",
                         IMU660RA_DRIVER_PIT_PERIOD_MS);
    return 0;
}

/**
 * @brief  PIT 中断处理函数 — 由 PIT_IRQHandler 调用
 * @note   读取加速度和陀螺仪数据, 更新全局变量
 *         调用频率 = 1000 / IMU660RA_DRIVER_PIT_PERIOD_MS Hz
 */
void imu660ra_driver_pit_handler(void)
{
    if (!driver_initialized)
    {
        return;
    }

    /* 读取传感器数据 (SPI 耗时约 69us × 2 = 138us @10MHz) */
    imu660ra_get_acc();
    imu660ra_get_gyro();
}

/**
 * @brief  读取加速度和陀螺仪数据 (手动调用版本)
 * @note   通常由 PIT ISR 自动调用, 无需手动调用.
 *         手动调用场景: 在主循环中需要即时数据时.
 */
void imu660ra_driver_read(void)
{
    imu660ra_get_acc();
    imu660ra_get_gyro();
}

/**
 * @brief  仅读取加速度数据
 */
void imu660ra_driver_read_acc(void)
{
    imu660ra_get_acc();
}

/**
 * @brief  仅读取陀螺仪数据
 */
void imu660ra_driver_read_gyro(void)
{
    imu660ra_get_gyro();
}
