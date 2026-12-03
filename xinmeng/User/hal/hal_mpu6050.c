#include "hal_mpu6050.h"
#include "app_config.h"
#include "i2c.h"

#define MPU_REG_SMPLRT_DIV      0x19U
#define MPU_REG_CONFIG          0x1AU
#define MPU_REG_GYRO_CONFIG     0x1BU
#define MPU_REG_ACCEL_CONFIG    0x1CU
#define MPU_REG_ACCEL_XOUT_H    0x3BU
#define MPU_REG_PWR_MGMT_1      0x6BU
#define MPU_REG_WHO_AM_I        0x75U

#define MPU_ACCEL_SCALE_2G      16384.0f
#define MPU_GYRO_SCALE_2000DPS  16.4f

static uint8_t s_mpu_addr = MPU6050_ADDR_PRIMARY;

static void mpu_delay_us(uint32_t us)
{
    volatile uint32_t cnt = us * 12U;
    while (cnt--)
    {
        __NOP();
    }
}

static void mpu_i2c_bus_recover(void)
{
    GPIO_InitTypeDef gpio = { 0 };

    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    for (uint8_t i = 0; i < 9U; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        mpu_delay_us(5U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        mpu_delay_us(5U);
    }

    /* 产生 STOP 信号释放 SDA */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    mpu_delay_us(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    mpu_delay_us(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    mpu_delay_us(5U);

    MX_I2C1_Init();
#if MPU6050_I2C_FAST_400K
    hi2c1.Init.ClockSpeed = 400000U;
    HAL_I2C_Init(&hi2c1);
#endif
}

static int8_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(&hi2c1, s_mpu_addr, reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1U, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return -1;
    }
    return 0;
}

static int8_t mpu_probe_addr(uint8_t addr)
{
    uint8_t who = 0U;
    if (HAL_I2C_IsDeviceReady(&hi2c1, addr, 2U, 5U) != HAL_OK)
    {
        return -1;
    }
    if (HAL_I2C_Mem_Read(&hi2c1, addr, MPU_REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                         &who, 1U, 5U) != HAL_OK)
    {
        return -1;
    }
    if (who == 0x00U || who == 0xFFU)
    {
        return -1;
    }
    return 0;
}

int8_t hal_mpu6050_init(void)
{
#if MPU6050_I2C_FAST_400K
    hi2c1.Init.ClockSpeed = 400000U;
    HAL_I2C_Init(&hi2c1);
#endif

    if (mpu_probe_addr(MPU6050_ADDR_PRIMARY) == 0)
    {
        s_mpu_addr = MPU6050_ADDR_PRIMARY;
    }
    else if (mpu_probe_addr(MPU6050_ADDR_ALT) == 0)
    {
        s_mpu_addr = MPU6050_ADDR_ALT;
    }
    else
    {
        mpu_i2c_bus_recover();
        if (mpu_probe_addr(MPU6050_ADDR_PRIMARY) == 0)
        {
            s_mpu_addr = MPU6050_ADDR_PRIMARY;
        }
        else if (mpu_probe_addr(MPU6050_ADDR_ALT) == 0)
        {
            s_mpu_addr = MPU6050_ADDR_ALT;
        }
        else
        {
            return -1;
        }
    }

    /* 复位并唤醒 MPU6050 */
    if (mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x80U) != 0)
    {
        return -1;
    }
    HAL_Delay(50U);

    if (mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x01U) != 0)   /* PLL with X axis gyro */
    {
        return -1;
    }
    if (mpu_write_reg(MPU_REG_SMPLRT_DIV, 0x04U) != 0)   /* 1kHz / (1+4) = 200Hz */
    {
        return -1;
    }
    if (mpu_write_reg(MPU_REG_CONFIG, 0x03U) != 0)       /* DLPF ~44Hz */
    {
        return -1;
    }
    if (mpu_write_reg(MPU_REG_GYRO_CONFIG, 0x18U) != 0)  /* ±2000 deg/s */
    {
        return -1;
    }
    if (mpu_write_reg(MPU_REG_ACCEL_CONFIG, 0x00U) != 0) /* ±2g */
    {
        return -1;
    }

    return 0;
}

int8_t hal_mpu6050_read_raw(mpu6050_raw_t *raw)
{
    static uint8_t s_fail_streak = 0U;
    uint8_t buf[14] = { 0 };
    if (raw == NULL)
    {
        return -1;
    }

    if (HAL_I2C_Mem_Read(&hi2c1, s_mpu_addr, MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                         buf, sizeof(buf), MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        s_fail_streak++;
        if (s_fail_streak >= 10U)
        {
            s_fail_streak = 0U;
            mpu_i2c_bus_recover();
        }
        return -1;
    }
    s_fail_streak = 0U;

    raw->accel_x = (int16_t)(((uint16_t)buf[0] << 8U) | buf[1]);
    raw->accel_y = (int16_t)(((uint16_t)buf[2] << 8U) | buf[3]);
    raw->accel_z = (int16_t)(((uint16_t)buf[4] << 8U) | buf[5]);
    raw->temp_raw = (int16_t)(((uint16_t)buf[6] << 8U) | buf[7]);
    raw->gyro_x = (int16_t)(((uint16_t)buf[8] << 8U) | buf[9]);
    raw->gyro_y = (int16_t)(((uint16_t)buf[10] << 8U) | buf[11]);
    raw->gyro_z = (int16_t)(((uint16_t)buf[12] << 8U) | buf[13]);

    return 0;
}

void hal_mpu6050_convert(const mpu6050_raw_t *raw,
                         float *ax_g, float *ay_g, float *az_g,
                         float *gx_dps, float *gy_dps, float *gz_dps)
{
    if (raw == NULL)
    {
        return;
    }
    if (ax_g)
    {
        *ax_g = (float)raw->accel_x / MPU_ACCEL_SCALE_2G;
    }
    if (ay_g)
    {
        *ay_g = (float)raw->accel_y / MPU_ACCEL_SCALE_2G;
    }
    if (az_g)
    {
        *az_g = (float)raw->accel_z / MPU_ACCEL_SCALE_2G;
    }
    if (gx_dps)
    {
        *gx_dps = (float)raw->gyro_x / MPU_GYRO_SCALE_2000DPS;
    }
    if (gy_dps)
    {
        *gy_dps = (float)raw->gyro_y / MPU_GYRO_SCALE_2000DPS;
    }
    if (gz_dps)
    {
        *gz_dps = (float)raw->gyro_z / MPU_GYRO_SCALE_2000DPS;
    }
}

uint8_t hal_mpu6050_get_addr(void)
{
    return s_mpu_addr;
}
