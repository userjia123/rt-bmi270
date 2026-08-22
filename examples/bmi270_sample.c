/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-08-22     print       the first version
 */

/**
 * @file    bmi270_sample.c
 * @brief   BMI270 示例程序：100Hz 姿态解算 + MSH 查询命令
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>
#include "bmi270.h"

/* 独立编译回退（未通过 Kconfig 配置时使用，按实际硬件修改） */
#ifndef BMI270_I2C_BUS_NAME
#define BMI270_I2C_BUS_NAME           "i2c2"
#endif
#ifndef BMI270_DEVICE_ADDR
#define BMI270_DEVICE_ADDR            0x69
#endif

static bmi270_t       imu;
static bmi270_quat_t  g_quat;
static bmi270_euler_t g_euler;
static rt_bool_t      g_valid = RT_FALSE;

static void imu_thread_entry(void *param)
{
    (void)param;
    float ax, ay, az, gx, gy, gz;

    while (1)
    {
        if (bmi270_read_accel(&imu, &ax, &ay, &az) != RT_EOK)
            continue;
        if (bmi270_read_gyro(&imu, &gx, &gy, &gz) != RT_EOK)
            continue;

        /* 100Hz 采样周期调用 Mahony 滤波 */
        bmi270_mahony_update(&imu, ax, ay, az, gx, gy, gz, 0.01f);

        bmi270_get_quat(&imu, &g_quat);
        bmi270_get_euler(&imu, &g_euler);
        g_valid = RT_TRUE;

        rt_thread_mdelay(10);
    }
}

static void bmi270_sample(int argc, char *argv[])
{
    if (argc >= 2 && rt_strcmp(argv[1], "start") == 0)
    {
        if (bmi270_init(&imu, BMI270_I2C_BUS_NAME, BMI270_DEVICE_ADDR) != RT_EOK)
        {
            rt_kprintf("bmi270 init failed\n");
            return;
        }

        rt_thread_t tid = rt_thread_create("bmi270",
                                           imu_thread_entry, RT_NULL,
                                           2048, 15, 10);
        if (tid == RT_NULL)
        {
            rt_kprintf("thread create failed\n");
            return;
        }
        rt_thread_startup(tid);
        rt_kprintf("bmi270 sampling started\n");
        return;
    }

    if (!g_valid)
    {
        rt_kprintf("no data yet, run: bmi270_sample start\n");
        return;
    }

    rt_kprintf("Quaternion: (w=%.4f, x=%.4f, y=%.4f, z=%.4f)\n",
               g_quat.q0, g_quat.q1, g_quat.q2, g_quat.q3);
    rt_kprintf("Euler: ROLL=%.1f  PITCH=%.1f  YAW=%.1f (deg)\n",
               g_euler.roll, g_euler.pitch, g_euler.yaw);
}
MSH_CMD_EXPORT(bmi270_sample, bmi270 sample: bmi270_sample [start]);
