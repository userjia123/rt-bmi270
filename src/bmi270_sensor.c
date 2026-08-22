/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-08-12     print       the first version
 */

/**
 * @file    bmi270_sensor.c
 * @brief   BMI270 IMU 对接 RT-Thread sensor 框架
 *          注册为加速度计设备: /dev/acce_bmi
 * @author  print
 * @date    2026-08-12
 * @version 1.0.0
 *
 * @note    I2C2 总线，地址 0x69
 *          加速度计数据通过 sensor fetch_data 读取（单位 mG）
 *          陀螺仪、四元数、欧拉角通过 bmi270.h 驱动 API 直接获取
 */

#define LOG_TAG  "sensor.bmi"
#define LOG_LVL  LOG_LVL_DBG
#include <rtdbg.h>

#include <rtthread.h>
#include <rtdevice.h>
#include <sensor.h>
#include "bmi270.h"

/* ─── 私有类型定义 ──────────────────────────────────────── */

/**
 * @brief BMI270 sensor 设备结构体
 */
typedef struct
{
    struct rt_sensor_device sensor;     /**< sensor 设备，必须第一字段         */
    bmi270_t                bmi;        /**< BMI270 驱动句柄                   */
} bmi270_sensor_dev_t;

/* ─── 私有变量 ─────────────────────────────────────────── */
static bmi270_sensor_dev_t s_bmi_dev;

/* ─── sensor ops 实现 ───────────────────────────────────── */

/**
 * @brief  读取加速度计数据
 *
 * @param  sensor sensor 设备指针
 * @param  buf    数据缓冲区，返回 rt_sensor_data
 * @param  len    缓冲区长度
 *
 * @return 1 成功读取 1 条数据
 * @return 0 读取失败
 */
static rt_size_t bmi_ops_fetch(struct rt_sensor_device *sensor,
                                void *buf, rt_size_t len)
{
    bmi270_sensor_dev_t *dev = (bmi270_sensor_dev_t *)sensor;
    struct rt_sensor_data *data = (struct rt_sensor_data *)buf;

    RT_ASSERT(buf != RT_NULL);
    if (len < 1) return 0;

    static rt_bool_t s_acce_ok = RT_FALSE;

    float ax, ay, az;
    if (bmi270_read_accel(&dev->bmi, &ax, &ay, &az) != RT_EOK)
    {
        if (s_acce_ok)
        {
            LOG_E("read accel failed");
            s_acce_ok = RT_FALSE;
        }
        return 0;
    }

    if (!s_acce_ok)
    {
        s_acce_ok = RT_TRUE;
    }

    /* sensor 框架加速度计单位为 mG（milli-g），1g = 1000 mG */
    data[0].type         = RT_SENSOR_CLASS_ACCE;
    data[0].data.acce.x  = (rt_int32_t)(ax * 1000.0f);
    data[0].data.acce.y  = (rt_int32_t)(ay * 1000.0f);
    data[0].data.acce.z  = (rt_int32_t)(az * 1000.0f);
    data[0].timestamp    = rt_sensor_get_ts();

    return 1;
}

/**
 * @brief  sensor 控制命令处理
 *
 * @param  sensor sensor 设备指针
 * @param  cmd    控制命令
 * @param  args   命令参数
 *
 * @return RT_EOK      命令执行成功
 * @return -RT_ENOSYS  不支持的命令
 */
static rt_err_t bmi_ops_control(struct rt_sensor_device *sensor,
                                 int cmd, void *args)
{
    bmi270_sensor_dev_t *dev = (bmi270_sensor_dev_t *)sensor;

    switch (cmd)
    {
    case RT_SENSOR_CTRL_GET_ID:
    {
        *(uint32_t *)args = (uint32_t)dev->bmi.addr;
        return RT_EOK;
    }
    case RT_SENSOR_CTRL_SET_POWER:
    {
        /* BMI270 无独立低功耗切换，仅占位 */
        return RT_EOK;
    }
    case RT_SENSOR_CTRL_SELF_TEST:
    {
        float dummy;
        return (bmi270_read_accel(&dev->bmi, &dummy, &dummy, &dummy) == RT_EOK)
               ? RT_EOK : -RT_ERROR;
    }
    default:
        return -RT_ENOSYS;
    }
}

/* ─── ops 表 ────────────────────────────────────────────── */
static const struct rt_sensor_ops s_bmi_ops =
{
    .fetch_data = bmi_ops_fetch,
    .control    = bmi_ops_control,
};

/* ─── 注册入口 ──────────────────────────────────────────── */

/**
 * @brief  BMI270 sensor 初始化入口
 *
 * 1. 初始化 BMI270 驱动（连接 I2C2）
 * 2. 配置 sensor 信息
 * 3. 注册为 /dev/acce_bmi
 *
 * @return RT_EOK   注册成功
 * @return 其他      注册失败
 */
static int bmi270_sensor_init(void)
{
    rt_err_t result;

    /* 1. 初始化 BMI270 驱动（总线/地址由 Kconfig 配置） */
    result = bmi270_init(&s_bmi_dev.bmi, BMI270_I2C_BUS_NAME, BMI270_DEVICE_ADDR);
    if (result != RT_EOK)
    {
        LOG_E("bmi270 init failed: %d", result);
        return result;
    }

    /* 2. 配置 sensor 信息 */
    struct rt_sensor_config cfg = {0};
    cfg.intf.type     = RT_SENSOR_INTF_I2C;
    cfg.intf.dev_name = BMI270_I2C_BUS_NAME;

    s_bmi_dev.sensor.info.type       = RT_SENSOR_CLASS_ACCE;
    s_bmi_dev.sensor.info.vendor     = RT_SENSOR_VENDOR_UNKNOWN;
    s_bmi_dev.sensor.info.model      = "bmi270";
    s_bmi_dev.sensor.info.unit       = RT_SENSOR_UNIT_MG;
    s_bmi_dev.sensor.info.intf_type  = RT_SENSOR_INTF_I2C;
    s_bmi_dev.sensor.info.range_max  = 16000;   /* ±16g = ±16000 mG */
    s_bmi_dev.sensor.info.range_min  = -16000;
    s_bmi_dev.sensor.info.period_min = 5;       /* 200Hz */

    s_bmi_dev.sensor.ops    = &s_bmi_ops;
    s_bmi_dev.sensor.config = cfg;

    /* 3. 注册 sensor 设备
     *    name="bmi" → sensor 框架加 "acce_" 前缀 → "/dev/acce_bmi" (9 字符)
     */
    result = rt_hw_sensor_register(&s_bmi_dev.sensor,
                                    "bmi",
                                    RT_DEVICE_FLAG_RDONLY,
                                    RT_NULL);
    if (result != RT_EOK)
    {
        LOG_E("sensor register failed: %d", result);
        return result;
    }

    LOG_I("BMI270 registered as /dev/acce_bmi");
    return RT_EOK;
}
INIT_APP_EXPORT(bmi270_sensor_init);
