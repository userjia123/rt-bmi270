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
 * @file    bmi270.c
 * @brief   BMI270 6-axis IMU 驱动实现（I2C + Mahony 互补滤波）
 * @author  print
 * @date    2026-08-12
 * @version 1.0.0
 */

#define LOG_TAG  "bmi270"
#define LOG_LVL  LOG_LVL_DBG
#include <rtdbg.h>

#include <rtthread.h>
#include <rtdevice.h>
#include <math.h>
#include "bmi270.h"
#include "bmi270_config.h"

/* ─── Mahony 滤波器参数 ─────────────────────────────────── */
#define BMI270_KP                   1.2f
#define BMI270_KI                   0.01f
#define BMI270_INTEGRAL_LIMIT       0.5f

/* ─── 初始化等待时间 ────────────────────────────────────── */
#define BMI270_POWERUP_DELAY_MS     50
#define BMI270_CONFIG_WAIT_MS       50
#define BMI270_I2C_RETRY_DELAY_MS   5
#define BMI270_I2C_RETRY_COUNT      3

/* ─── 私有函数声明 ──────────────────────────────────────── */
static rt_err_t bmi270_read_reg(bmi270_t   *dev,
                                 rt_uint8_t  reg,
                                 rt_uint8_t *val);
static rt_err_t bmi270_write_reg(bmi270_t   *dev,
                                  rt_uint8_t reg,
                                  rt_uint8_t val);
static rt_err_t bmi270_write_multi(bmi270_t        *dev,
                                    rt_uint8_t      reg,
                                    const rt_uint8_t *buf,
                                    rt_uint16_t     len);

/* ─── 快速平方根倒数（Quake III 经典实现） ──────────────── */
static inline float inv_sqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

static inline float constrain_f(float value, float min_val, float max_val)
{
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

/* ══════════════════════════════════════════════════════════
 * 公开函数实现
 * ══════════════════════════════════════════════════════════ */

/**
 * @brief  初始化 BMI270 驱动
 *
 * 1. 查找 I2C 总线
 * 2. 验证芯片 ID (0x24)
 * 3. 关闭省电模式
 * 4. 上传配置文件 (8KB firmware)
 * 5. 使能传感器（加速度计 + 陀螺仪 + 温度计）
 * 6. 配置量程和采样率
 * 7. 初始化 Mahony 滤波器
 */
rt_err_t bmi270_init(bmi270_t *dev, const char *i2c_name, rt_uint8_t addr)
{
    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(i2c_name != RT_NULL);

    rt_err_t result;
    rt_uint8_t val;

    /* 1. 查找 I2C 总线 */
    dev->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(i2c_name);
    if (dev->i2c_bus == RT_NULL)
    {
        LOG_E("i2c bus '%s' not found", i2c_name);
        return -RT_ERROR;
    }
    dev->addr = addr;
    rt_thread_mdelay(BMI270_POWERUP_DELAY_MS);

    /* 2. 验证芯片 ID */
    result = bmi270_read_reg(dev, BMI270_REG_CHIP_ID, &val);
    if (result != RT_EOK || val != BMI270_CHIP_ID_VAL)
    {
        LOG_E("chip id mismatch: 0x%02X (expected 0x%02X)", val, BMI270_CHIP_ID_VAL);
        return -RT_ERROR;
    }
    LOG_I("chip id OK (0x24)");

    /* 3. 关闭省电模式 */
    result = bmi270_write_reg(dev, BMI270_REG_PWR_CONF, 0x00);
    if (result != RT_EOK) return result;
    rt_thread_mdelay(2);

    /* 4. 上传配置文件 */
    result = bmi270_write_reg(dev, BMI270_REG_INIT_CTRL, 0x00);
    if (result != RT_EOK) return result;

    result = bmi270_write_multi(dev, BMI270_REG_INIT_DATA,
                                 bmi270_config_file, sizeof(bmi270_config_file));
    if (result != RT_EOK) return result;

    result = bmi270_write_reg(dev, BMI270_REG_INIT_CTRL, 0x01);
    if (result != RT_EOK) return result;
    rt_thread_mdelay(BMI270_CONFIG_WAIT_MS);

    /* 5. 验证配置是否生效 */
    result = bmi270_read_reg(dev, BMI270_REG_INTERNAL_STATUS, &val);
    if (result != RT_EOK || val == 0x00)
    {
        LOG_E("config not effective (INTERNAL_STATUS=0x%02X)", val);
        return -RT_ERROR;
    }
    LOG_I("config uploaded OK");

    /* 6. 使能传感器 */
    result = bmi270_write_reg(dev, BMI270_REG_CMD, BMI270_CMD_SENSOR_EN);
    if (result != RT_EOK) return result;

    /* 7. I2C 模式 */
    result = bmi270_write_reg(dev, BMI270_REG_NV_CONF, 0x00);
    if (result != RT_EOK) return result;
    result = bmi270_write_reg(dev, BMI270_REG_IF_CONF, 0x00);
    if (result != RT_EOK) return result;

    /* 8. 陀螺仪：±2000dps, 200Hz, 3dB 滤波 */
    result = bmi270_write_reg(dev, BMI270_REG_GYR_RANGE, BMI270_GYR_RANGE_2000DPS);
    if (result != RT_EOK) return result;
    result = bmi270_write_reg(dev, BMI270_REG_GYR_CONF,
                              BMI270_ODR_200HZ | 0x20 | 0x80);
    if (result != RT_EOK) return result;

    /* 9. 加速度计：±16g, 200Hz, 3dB 滤波 */
    result = bmi270_write_reg(dev, BMI270_REG_ACC_RANGE, BMI270_ACC_RANGE_16G);
    if (result != RT_EOK) return result;
    result = bmi270_write_reg(dev, BMI270_REG_ACC_CONF,
                              BMI270_ODR_200HZ | 0x20 | 0x80);
    if (result != RT_EOK) return result;
    rt_thread_mdelay(10);

    /* 10. 灵敏度参数 */
    dev->accel_sens = BMI270_ACC_SENS_16G;
    dev->gyr_sens   = BMI270_GYR_SENS_2000;

    /* 11. 初始化 Mahony 滤波器 */
    dev->q[0] = 1.0f;
    dev->q[1] = 0.0f;
    dev->q[2] = 0.0f;
    dev->q[3] = 0.0f;
    dev->integralFBx = 0.0f;
    dev->integralFBy = 0.0f;
    dev->integralFBz = 0.0f;

    LOG_I("init ok, bus=%s addr=0x%02X", i2c_name, addr);
    return RT_EOK;
}

/**
 * @brief  读单个寄存器（诊断用公开接口）
 */
rt_err_t bmi270_read_reg_raw(bmi270_t *dev, rt_uint8_t reg, rt_uint8_t *val)
{
    return bmi270_read_reg(dev, reg, val);
}

/**
 * @brief  读取加速度计数据（单位：g）
 */
rt_err_t bmi270_read_accel(bmi270_t *dev, float *ax, float *ay, float *az)
{
    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(ax != RT_NULL && ay != RT_NULL && az != RT_NULL);

    rt_uint8_t lsb, msb;
    rt_int16_t raw;
    rt_err_t result;

    result = bmi270_read_reg(dev, BMI270_REG_ACC_X_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_ACC_X_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *ax = (float)raw / dev->accel_sens;

    result = bmi270_read_reg(dev, BMI270_REG_ACC_Y_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_ACC_Y_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *ay = (float)raw / dev->accel_sens;

    result = bmi270_read_reg(dev, BMI270_REG_ACC_Z_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_ACC_Z_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *az = (float)raw / dev->accel_sens;

    return RT_EOK;
}

/**
 * @brief  读取陀螺仪数据（单位：rad/s）
 */
rt_err_t bmi270_read_gyro(bmi270_t *dev, float *gx, float *gy, float *gz)
{
    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(gx != RT_NULL && gy != RT_NULL && gz != RT_NULL);

    rt_uint8_t lsb, msb;
    rt_int16_t raw;
    rt_err_t result;

    result = bmi270_read_reg(dev, BMI270_REG_GYR_X_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_GYR_X_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *gx = ((float)raw / dev->gyr_sens) * BMI270_DEG2RAD;

    result = bmi270_read_reg(dev, BMI270_REG_GYR_Y_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_GYR_Y_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *gy = ((float)raw / dev->gyr_sens) * BMI270_DEG2RAD;

    result = bmi270_read_reg(dev, BMI270_REG_GYR_Z_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_GYR_Z_MSB, &msb);
    if (result != RT_EOK) return result;
    raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *gz = ((float)raw / dev->gyr_sens) * BMI270_DEG2RAD;

    return RT_EOK;
}

/**
 * @brief  Mahony 互补滤波器更新
 *
 * 使用 PI 反馈 + 重力方向误差校正，融合加速度计与陀螺仪数据。
 */
void bmi270_mahony_update(bmi270_t *dev,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          float dt)
{
    RT_ASSERT(dev != RT_NULL);

    float q0 = dev->q[0], q1 = dev->q[1], q2 = dev->q[2], q3 = dev->q[3];
    float acc_mag = ax * ax + ay * ay + az * az;

    /* 加速度有效时做重力方向校正 */
    if (acc_mag > 0.01f)
    {
        float recip = inv_sqrt(acc_mag);
        ax *= recip;
        ay *= recip;
        az *= recip;

        /* 重力在机体坐标系的投影 */
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 叉积得到误差 */
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        /* 积分项（消除陀螺仪零偏） */
        dev->integralFBx += BMI270_KI * ex * dt;
        dev->integralFBy += BMI270_KI * ey * dt;
        dev->integralFBz += BMI270_KI * ez * dt;

        dev->integralFBx = constrain_f(dev->integralFBx,
                                       -BMI270_INTEGRAL_LIMIT, BMI270_INTEGRAL_LIMIT);
        dev->integralFBy = constrain_f(dev->integralFBy,
                                       -BMI270_INTEGRAL_LIMIT, BMI270_INTEGRAL_LIMIT);
        dev->integralFBz = constrain_f(dev->integralFBz,
                                       -BMI270_INTEGRAL_LIMIT, BMI270_INTEGRAL_LIMIT);

        /* PI 反馈校正角速度 */
        gx += BMI270_KP * ex + dev->integralFBx;
        gy += BMI270_KP * ey + dev->integralFBy;
        gz += BMI270_KP * ez + dev->integralFBz;
    }

    /* 四元数一阶积分 */
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    /* 归一化 */
    float norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    dev->q[0] = q0 * norm;
    dev->q[1] = q1 * norm;
    dev->q[2] = q2 * norm;
    dev->q[3] = q3 * norm;
}

/**
 * @brief  获取当前姿态四元数
 */
rt_err_t bmi270_get_quat(bmi270_t *dev, bmi270_quat_t *quat)
{
    RT_ASSERT(dev != RT_NULL);
    if (quat == RT_NULL) return -RT_EINVAL;

    quat->q0 = dev->q[0];
    quat->q1 = dev->q[1];
    quat->q2 = dev->q[2];
    quat->q3 = dev->q[3];
    return RT_EOK;
}

/**
 * @brief  获取当前姿态欧拉角（°）
 */
rt_err_t bmi270_get_euler(bmi270_t *dev, bmi270_euler_t *euler)
{
    RT_ASSERT(dev != RT_NULL);
    if (euler == RT_NULL) return -RT_EINVAL;

    float q0 = dev->q[0], q1 = dev->q[1], q2 = dev->q[2], q3 = dev->q[3];

    euler->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3),
                          1.0f - 2.0f * (q1 * q1 + q2 * q2)) * BMI270_RAD2DEG;

    float sp = 2.0f * (q0 * q2 - q3 * q1);
    if (sp > 1.0f) sp = 1.0f;
    if (sp < -1.0f) sp = -1.0f;
    euler->pitch = asinf(sp) * BMI270_RAD2DEG;

    euler->yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2),
                          1.0f - 2.0f * (q2 * q2 + q3 * q3)) * BMI270_RAD2DEG;

    return RT_EOK;
}

/**
 * @brief  读取芯片温度（°C）
 */
rt_err_t bmi270_read_temp(bmi270_t *dev, float *temp_c)
{
    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(temp_c != RT_NULL);

    rt_uint8_t lsb, msb;
    rt_err_t result;

    result = bmi270_read_reg(dev, BMI270_REG_TEMP_LSB, &lsb);
    if (result != RT_EOK) return result;
    result = bmi270_read_reg(dev, BMI270_REG_TEMP_MSB, &msb);
    if (result != RT_EOK) return result;

    rt_int16_t raw = (rt_int16_t)((rt_uint16_t)lsb | ((rt_uint16_t)msb << 8));
    *temp_c = 23.0f + (float)raw / 512.0f;
    return RT_EOK;
}

/* ══════════════════════════════════════════════════════════
 * 私有函数实现 — I2C 底层操作
 * ══════════════════════════════════════════════════════════ */

/**
 * @brief  I2C 读单个寄存器
 *
 * 带错误抑制和自动重试。首次失败打 LOG_E，后续静默，恢复后打 LOG_I。
 */
static rt_err_t bmi270_read_reg(bmi270_t   *dev,
                                 rt_uint8_t  reg,
                                 rt_uint8_t *val)
{
    static rt_uint32_t s_err_cnt = 0;

    struct rt_i2c_msg msgs[2];

    msgs[0].addr  = dev->addr;
    msgs[0].flags = RT_I2C_WR | RT_I2C_NO_STOP;
    msgs[0].buf   = &reg;
    msgs[0].len   = 1;

    msgs[1].addr  = dev->addr;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf   = val;
    msgs[1].len   = 1;

    if (rt_i2c_transfer(dev->i2c_bus, msgs, 2) != 2)
    {
        for (int retry = 0; retry < BMI270_I2C_RETRY_COUNT; retry++)
        {
            rt_thread_mdelay(BMI270_I2C_RETRY_DELAY_MS);
            if (rt_i2c_transfer(dev->i2c_bus, msgs, 2) == 2)
            {
                if (s_err_cnt > 0)
                {
                    LOG_I("i2c recovered after %u failures",
                          (unsigned)s_err_cnt);
                    s_err_cnt = 0;
                }
                return RT_EOK;
            }
        }

        if (s_err_cnt == 0)
            LOG_E("i2c read reg 0x%02X failed (suppressing further)", reg);
        s_err_cnt++;
        return -RT_ERROR;
    }

    if (s_err_cnt > 0) s_err_cnt = 0;
    return RT_EOK;
}

/**
 * @brief  I2C 写单个寄存器
 */
static rt_err_t bmi270_write_reg(bmi270_t   *dev,
                                  rt_uint8_t reg,
                                  rt_uint8_t val)
{
    static rt_uint32_t s_err_cnt = 0;

    rt_uint8_t buf[2];
    struct rt_i2c_msg msg;

    buf[0] = reg;
    buf[1] = val;

    msg.addr  = dev->addr;
    msg.flags = RT_I2C_WR;
    msg.buf   = buf;
    msg.len   = 2;

    if (rt_i2c_transfer(dev->i2c_bus, &msg, 1) != 1)
    {
        for (int retry = 0; retry < BMI270_I2C_RETRY_COUNT; retry++)
        {
            rt_thread_mdelay(BMI270_I2C_RETRY_DELAY_MS);
            if (rt_i2c_transfer(dev->i2c_bus, &msg, 1) == 1)
            {
                if (s_err_cnt > 0) s_err_cnt = 0;
                return RT_EOK;
            }
        }

        if (s_err_cnt == 0)
            LOG_E("i2c write reg 0x%02X failed (suppressing further)", reg);
        s_err_cnt++;
        return -RT_ERROR;
    }

    if (s_err_cnt > 0) s_err_cnt = 0;
    return RT_EOK;
}

/**
 * @brief  I2C 连续写多字节（用于上传配置文件）
 */
static rt_err_t bmi270_write_multi(bmi270_t        *dev,
                                    rt_uint8_t      reg,
                                    const rt_uint8_t *data,
                                    rt_uint16_t     len)
{
    rt_uint8_t *buf = rt_malloc((rt_size_t)len + 1);
    if (buf == RT_NULL)
    {
        LOG_E("malloc for write_multi failed");
        return -RT_ENOMEM;
    }

    buf[0] = reg;
    rt_memcpy(buf + 1, data, len);

    struct rt_i2c_msg msg;
    msg.addr  = dev->addr;
    msg.flags = RT_I2C_WR;
    msg.buf   = buf;
    msg.len   = (rt_uint16_t)(len + 1);

    rt_err_t result = RT_EOK;
    if (rt_i2c_transfer(dev->i2c_bus, &msg, 1) != 1)
    {
        LOG_E("i2c write multi reg=0x%02X len=%d failed", reg, len);
        result = -RT_ERROR;
    }

    rt_free(buf);
    return result;
}
