#ifndef __HAL_MPU6050_H__
#define __HAL_MPU6050_H__

#include "common_typedef.h"

/* 返回 0 表示成功探测并初始化, 非 0 表示失败 */
int8_t hal_mpu6050_init(void);

/* 读取 6 轴原始数据; 返回 0 成功, 非 0 失败并尝试总线恢复 */
int8_t hal_mpu6050_read_raw(mpu6050_raw_t *raw);

/* 将原始量转化为物理单位: g 与 deg/s */
void hal_mpu6050_convert(const mpu6050_raw_t *raw,
                         float *ax_g, float *ay_g, float *az_g,
                         float *gx_dps, float *gy_dps, float *gz_dps);

uint8_t hal_mpu6050_get_addr(void);

#endif /* __HAL_MPU6050_H__ */
