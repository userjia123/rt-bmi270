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
 * @file    bmi270.h
 * @brief   BMI270 6-axis IMU 驱动（加速度计 + 陀螺仪）
 *          集成 Mahony 互补滤波姿态解算，支持四元数和欧拉角输出
 * @author  print
 * @date    2026-08-12
 * @version 1.0.0
 *
 * @note    通过 RT-Thread I2C 总线框架访问，默认地址 0x68
 *          I2C 地址：SDO 接 GND 时为 0x68，接 VDDIO 时为 0x69
 *          寄存器地址参考官方例程修正
 */

#ifndef USER_DRIVERS_BMI270_BMI270_H_
#define USER_DRIVERS_BMI270_BMI270_H_

#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* 公开宏常量                                                           */
/* ------------------------------------------------------------------ */

/** BMI270 默认 I2C 从机地址（7-bit，SDO=GND） */
#define BMI270_I2C_ADDR               0x68

/** BMI270 备选 I2C 地址（SDO=VDDIO） */
#define BMI270_I2C_ADDR_ALT           0x69

/* ─── 总线/设备配置（可由 Kconfig 生成到 rtconfig.h 覆盖） ── */
#ifndef BMI270_I2C_BUS_NAME
#define BMI270_I2C_BUS_NAME           "i2c2"
#endif

#ifndef BMI270_DEVICE_ADDR
#define BMI270_DEVICE_ADDR            BMI270_I2C_ADDR_ALT
#endif

/* 寄存器地址（与官方例程一致） */
#define BMI270_REG_CHIP_ID            0x00
#define BMI270_REG_ERR_REG            0x02
#define BMI270_REG_STATUS             0x03
#define BMI270_REG_ACC_X_LSB          0x0C
#define BMI270_REG_ACC_X_MSB          0x0D
#define BMI270_REG_ACC_Y_LSB          0x0E
#define BMI270_REG_ACC_Y_MSB          0x0F
#define BMI270_REG_ACC_Z_LSB          0x10
#define BMI270_REG_ACC_Z_MSB          0x11
#define BMI270_REG_GYR_X_LSB          0x12
#define BMI270_REG_GYR_X_MSB          0x13
#define BMI270_REG_GYR_Y_LSB          0x14
#define BMI270_REG_GYR_Y_MSB          0x15
#define BMI270_REG_GYR_Z_LSB          0x16
#define BMI270_REG_GYR_Z_MSB          0x17
#define BMI270_REG_INTERNAL_STATUS    0x21   /**< 内部状态（config 上传后检查） */
#define BMI270_REG_TEMP_LSB           0x22   /**< 温度低字节                    */
#define BMI270_REG_TEMP_MSB           0x23   /**< 温度高字节                    */
#define BMI270_REG_ACC_CONF           0x40
#define BMI270_REG_ACC_RANGE          0x41
#define BMI270_REG_GYR_CONF           0x42
#define BMI270_REG_GYR_RANGE          0x43
#define BMI270_REG_INIT_CTRL          0x59   /**< 初始化控制寄存器              */
#define BMI270_REG_INIT_DATA          0x5E   /**< 初始化数据寄存器              */
#define BMI270_REG_IF_CONF            0x6B   /**< 接口配置                      */
#define BMI270_REG_NV_CONF            0x70   /**< NVM 配置（SPI/I2C 模式选择）  */
#define BMI270_REG_PWR_CONF           0x7C   /**< 电源配置                      */
#define BMI270_REG_CMD                0x7D   /**< 命令寄存器                    */

/* 芯片 ID */
#define BMI270_CHIP_ID_VAL            0x24

/* 命令 */
#define BMI270_CMD_SOFT_RESET         0xB6   /**< 软复位                        */
#define BMI270_CMD_SENSOR_EN          0x0E   /**< 使能 accel + gyro + temp      */
#define BMI270_CMD_FIFO_FLUSH         0xB0

/* 加速度计量程 (ACC_RANGE) */
#define BMI270_ACC_RANGE_2G           0x00
#define BMI270_ACC_RANGE_4G           0x01
#define BMI270_ACC_RANGE_8G           0x02
#define BMI270_ACC_RANGE_16G          0x03

/* 陀螺仪量程 (GYR_RANGE) */
#define BMI270_GYR_RANGE_2000DPS      0x00
#define BMI270_GYR_RANGE_1000DPS      0x01
#define BMI270_GYR_RANGE_500DPS       0x02
#define BMI270_GYR_RANGE_250DPS       0x03
#define BMI270_GYR_RANGE_125DPS       0x04

/* 采样率 (ODR) */
#define BMI270_ODR_25HZ               0x06
#define BMI270_ODR_50HZ               0x07
#define BMI270_ODR_100HZ              0x08
#define BMI270_ODR_200HZ              0x09

/* 加速度计灵敏度：LSB/g */
#define BMI270_ACC_SENS_2G            16384.0f
#define BMI270_ACC_SENS_4G            8192.0f
#define BMI270_ACC_SENS_8G            4096.0f
#define BMI270_ACC_SENS_16G           2048.0f

/* 陀螺仪灵敏度：LSB/dps */
#define BMI270_GYR_SENS_2000          16.4f
#define BMI270_GYR_SENS_1000          32.8f
#define BMI270_GYR_SENS_500           65.6f
#define BMI270_GYR_SENS_250           131.2f
#define BMI270_GYR_SENS_125           262.4f

/* 度 → 弧度 */
#define BMI270_DEG2RAD                (3.14159265f / 180.0f)

/* 弧度 → 度 */
#define BMI270_RAD2DEG                (180.0f / 3.14159265f)

/* ------------------------------------------------------------------ */
/* 公开类型定义                                                         */
/* ------------------------------------------------------------------ */

/**
 * @brief  BMI270 驱动句柄
 */
typedef struct
{
    struct rt_i2c_bus_device *i2c_bus;    /**< I2C 总线设备指针              */
    rt_uint8_t                addr;       /**< 7-bit 从机地址                */
    float                     accel_sens; /**< 加速度计灵敏度 LSB/g          */
    float                     gyr_sens;   /**< 陀螺仪灵敏度 LSB/dps          */

    /* Mahony 互补滤波器状态 */
    float q[4];                            /**< 四元数 [q0,q1,q2,q3]        */
    float integralFBx, integralFBy, integralFBz;  /**< 积分反馈              */
} bmi270_t;

/**
 * @brief  四元数数据结构
 */
typedef struct
{
    float q0;   /**< w 分量 */
    float q1;   /**< x 分量 */
    float q2;   /**< y 分量 */
    float q3;   /**< z 分量 */
} bmi270_quat_t;

/**
 * @brief  欧拉角数据结构（度）
 */
typedef struct
{
    float roll;    /**< 横滚角（°） */
    float pitch;   /**< 俯仰角（°） */
    float yaw;     /**< 偏航角（°） */
} bmi270_euler_t;

/* ------------------------------------------------------------------ */
/* 公开函数声明                                                         */
/* ------------------------------------------------------------------ */

rt_err_t bmi270_read_reg_raw(bmi270_t *dev, rt_uint8_t reg, rt_uint8_t *val);
rt_err_t bmi270_init(bmi270_t *dev, const char *i2c_name, rt_uint8_t addr);

rt_err_t bmi270_read_accel(bmi270_t *dev, float *ax, float *ay, float *az);
rt_err_t bmi270_read_gyro(bmi270_t *dev, float *gx, float *gy, float *gz);

void bmi270_mahony_update(bmi270_t *dev,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          float dt);

rt_err_t bmi270_get_quat(bmi270_t *dev, bmi270_quat_t *quat);
rt_err_t bmi270_get_euler(bmi270_t *dev, bmi270_euler_t *euler);
rt_err_t bmi270_read_temp(bmi270_t *dev, float *temp_c);

#ifdef __cplusplus
}
#endif

#endif /* USER_DRIVERS_BMI270_BMI270_H_ */
