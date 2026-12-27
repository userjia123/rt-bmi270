# BMI270 6-axis IMU Driver for RT-Thread

**BMI270 六轴惯性测量单元驱动，内置 Mahony 互补滤波，直接输出四元数与欧拉角。**

[![license](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![rt-thread](https://img.shields.io/badge/RT--Thread-%3E%3D4.1.0-green.svg)](https://www.rt-thread.io/)

---

## 1. 简介

本软件包提供 Bosch BMI270 六轴 IMU（3 轴加速度计 + 3 轴陀螺仪）的 RT-Thread 驱动：

- 自动上传 8KB 配置固件（**必需，否则数据恒为 0**，见[注意事项](#6-注意事项)）
- 可对接 RT-Thread sensor 框架（注册为 `/dev/acce_bmi`）
- 内置 Mahony 互补滤波，驱动层直接输出四元数（w,x,y,z）和欧拉角（°）
- 逐字节 I2C 读取 + 自动重试，兼容软 I2C（bit-bang）总线
- 示例程序 + MSH 姿态查询命令

### 资源占用

| 项 | 占用 |
|---|---|
| ROM | ~12 KB（含 8KB 配置固件） |
| RAM | ~1.5 KB |
| I2C | 1 路（软/硬 I2C 均可，建议 ≥100kHz） |

### 依赖

- RT-Thread ≥ 4.1.0
- I2C 设备驱动（`RT_USING_I2C`）
- 可选：sensor 框架（`RT_USING_SENSOR`）
- 数学库（`libm`，用于 Mahony 滤波）

---

## 2. 获取方式

- **RT-Thread Studio / menuconfig**：`RT-Thread online packages → peripheral libraries and drivers → sensors drivers → BMI270`
- **手动**：在 RT-Thread 工程根目录执行 `git clone https://github.com/userjia123/rt-bmi270.git packages/rt-bmi270`

---

## 3. 配置项（Kconfig）

| 配置 | 说明 | 默认 |
|---|---|---|
| `PKG_USING_BMI270` | 启用本软件包 | n |
| `BMI270_USING_SENSOR_FRAMEWORK` | 注册为 sensor 设备 `/dev/acce_bmi` | y |
| `BMI270_I2C_BUS_NAME` | I2C 总线名 | `"i2c2"` |
| `BMI270_DEVICE_ADDR` | 7-bit 地址（SDO=GND: 0x68，SDO=VDDIO: 0x69） | `0x69` |
| `BMI270_USING_SAMPLE` | 编译示例程序（MSH: `bmi270_sample`） | n |

---

## 4. 使用示例

```c
#include <rtthread.h>
#include "bmi270.h"

static bmi270_t imu;

static void imu_thread_entry(void *param)
{
    float ax, ay, az, gx, gy, gz;
    bmi270_quat_t  quat;
    bmi270_euler_t euler;

    bmi270_init(&imu, BMI270_I2C_BUS_NAME, BMI270_DEVICE_ADDR);

    while (1)
    {
        /* 读取原始数据（g / rad/s） */
        bmi270_read_accel(&imu, &ax, &ay, &az);
        bmi270_read_gyro(&imu, &gx, &gy, &gz);

        /* 姿态解算（200Hz 调用一次） */
        bmi270_mahony_update(&imu, ax, ay, az, gx, gy, gz, 0.005f);

        /* 获取姿态 */
        bmi270_get_quat(&imu, &quat);
        bmi270_get_euler(&imu, &euler);
        rt_kprintf("roll=%.1f pitch=%.1f yaw=%.1f\n",
                   euler.roll, euler.pitch, euler.yaw);

        rt_thread_mdelay(5);
    }
}
```

通过 sensor 框架读取加速度（可选）：

```c
rt_device_t dev = rt_device_find("acce_bmi");
rt_device_open(dev, RT_DEVICE_FLAG_RDONLY);

struct rt_sensor_data data;
rt_device_read(dev, 0, &data, 1);
/* data.data.acce.x/y/z 单位 mG */
```

### MSH 命令

启用示例程序（`BMI270_USING_SAMPLE=y`）后，MSH 提供以下命令：

```bash
msh > bmi270_sample start     # 启动姿态解算线程（100Hz 采样）
msh > bmi270_sample           # 查询当前姿态（四元数 + 欧拉角）

# 输出示例：
Quaternion: (w=0.5790, x=-0.4250, y=0.5053, z=0.4748)
Euler: ROLL=-5.5  PITCH=81.4  YAW=72.3 (deg)
```

![MSH 命令测试截图](figures/msh_demo.jpeg)

![MSH 命令测试动图](figures/msh_demo.gif)

---

## 5. API 一览

| 函数 | 说明 |
|---|---|
| `bmi270_init(dev, bus, addr)` | 初始化（校验 ID → 上传固件 → 配置 → Mahony 复位） |
| `bmi270_read_accel(dev, &ax,&ay,&az)` | 读加速度（g） |
| `bmi270_read_gyro(dev, &gx,&gy,&gz)` | 读角速度（rad/s） |
| `bmi270_mahony_update(dev, ax..gz, dt)` | Mahony 滤波单步更新 |
| `bmi270_get_quat(dev, &quat)` | 获取四元数 |
| `bmi270_get_euler(dev, &euler)` | 获取欧拉角（°） |
| `bmi270_read_temp(dev, &temp)` | 读芯片温度（°C） |
| `bmi270_read_reg_raw(dev, reg, &val)` | 诊断用单寄存器读 |

---

## 6. 注意事项（踩坑实录）

**这些是本驱动开发过程中实测发现的坑，请务必阅读：**

1. **配置固件必须上传！** BMI270 与其他 Bosch 传感器不同，初始化必须将 8KB 配置固件（`bmi270_config.h`）通过 `INIT_CTRL`/`INIT_DATA` 寄存器写入芯片，否则寄存器可读写、状态位正常，但**数据恒为 0x0000**。上传后用 `INTERNAL_STATUS`（0x21）非零校验生效。

2. **寄存器地址以实测为准。** 不同版本数据手册的寄存器映射存在差异（本驱动实测：`PWR_CONF=0x7C`、`CMD=0x7D`、温度=`0x22~0x23`）。移植到其他硬件版本时若读不到数据，先用 `bmi270_read_reg_raw` 核对寄存器。

3. **软 I2C 多字节读兼容性。** 部分软 I2C（bit-bang）驱动在多字节连续读（len>1 + Repeated START）时偶发失败。本驱动采用**逐字节读取**规避，代价是单次采样需要 12 次 I2C 事务（200Hz 采样约 44% 总线占用率，实测稳定）。

4. **与 RT-Thread ≤4.1.1 软 I2C 的配合。** 若总线上有其他设备使用 `RT_I2C_NO_STOP` 且可能 NACK（如离线设备），旧版 `i2c-bit-ops.c` 在失败时不发 STOP，会锁死总线。建议：离线设备做探测后退出轮询（本驱动无需修改，这是总线层面的注意事项）。

5. **Yaw 漂移。** 六轴 IMU 无磁力计，yaw 随时间漂移（Mahony 的积分项只能抑制、不能消除）。需要绝对航向时外接磁力计。

---

## 7. 联系方式

- 维护者：su-jinx
- 邮箱：mr_sj@qq.com
- 问题反馈：[GitHub Issues](https://github.com/userjia123/rt-bmi270/issues)
