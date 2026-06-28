#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define I2C_PORT i2c0
#define I2C_SDA_PIN 4
#define I2C_SCL_PIN 5
#define I2C_BAUDRATE 100000

#define MPU6050_ADDR 0x68

#define MPU6050_REG_WHO_AM_I      0x75
#define MPU6050_REG_PWR_MGMT_1    0x6B
#define MPU6050_REG_GYRO_CONFIG   0x1B
#define MPU6050_REG_GYRO_XOUT_H   0x43

#define GYRO_SCALE_250_DPS 131.0f

static bool mpu6050_write_u8(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { reg, value };
    int result = i2c_write_blocking(I2C_PORT, MPU6050_ADDR, data, 2, false);
    return result == 2;
}

static bool mpu6050_read_u8(uint8_t reg, uint8_t *value)
{
    int result = i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &reg, 1, true);
    if (result != 1)
    {
        return false;
    }

    result = i2c_read_blocking(I2C_PORT, MPU6050_ADDR, value, 1, false);
    return result == 1;
}

static bool mpu6050_read_bytes(uint8_t reg, uint8_t *buffer, size_t length)
{
    int result = i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &reg, 1, true);
    if (result != 1)
    {
        return false;
    }

    result = i2c_read_blocking(I2C_PORT, MPU6050_ADDR, buffer, length, false);
    return result == (int)length;
}

static int16_t combine_i16(uint8_t high, uint8_t low)
{
    return (int16_t)((high << 8) | low);
}

static bool mpu6050_init(void)
{
    uint8_t who_am_i = 0;

    if (!mpu6050_read_u8(MPU6050_REG_WHO_AM_I, &who_am_i))
    {
        printf("ERROR: Failed to read WHO_AM_I register.\n");
        return false;
    }

    printf("WHO_AM_I = 0x%02X\n", who_am_i);

    if (who_am_i != 0x68 && who_am_i != 0x70)
    {
        printf("ERROR: Unexpected WHO_AM_I value. Expected 0x68 or 0x70.\n");
        return false;
    }

    // Wake the MPU-6050. Default after reset is sleep mode.
    if (!mpu6050_write_u8(MPU6050_REG_PWR_MGMT_1, 0x00))
    {
        printf("ERROR: Failed to wake MPU-6050.\n");
        return false;
    }

    sleep_ms(100);

    // Gyro full-scale range = +/-250 deg/s.
    // FS_SEL = 0, sensitivity = 131 LSB/(deg/s)
    if (!mpu6050_write_u8(MPU6050_REG_GYRO_CONFIG, 0x00))
    {
        printf("ERROR: Failed to configure gyroscope.\n");
        return false;
    }

    printf("MPU-6050 initialised successfully.\n");
    return true;
}

static bool mpu6050_read_gyro(float *gyro_x_dps,
                              float *gyro_y_dps,
                              float *gyro_z_dps)
{
    uint8_t data[6];

    if (!mpu6050_read_bytes(MPU6050_REG_GYRO_XOUT_H, data, sizeof(data)))
    {
        return false;
    }

    int16_t raw_x = combine_i16(data[0], data[1]);
    int16_t raw_y = combine_i16(data[2], data[3]);
    int16_t raw_z = combine_i16(data[4], data[5]);

    *gyro_x_dps = (float)raw_x / GYRO_SCALE_250_DPS;
    *gyro_y_dps = (float)raw_y / GYRO_SCALE_250_DPS;
    *gyro_z_dps = (float)raw_z / GYRO_SCALE_250_DPS;

    return true;
}

int main(void)
{
    stdio_init_all();
    sleep_ms(10000);

    printf("\nPiQuad MPU-6050 gyro test\n");
    printf("I2C: SDA=GP%d, SCL=GP%d, baud=%d Hz\n",
           I2C_SDA_PIN,
           I2C_SCL_PIN,
           I2C_BAUDRATE);

    i2c_init(I2C_PORT, I2C_BAUDRATE);

    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);

    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    if (!mpu6050_init())
    {
        while (true)
        {
            printf("MPU-6050 init failed. Check wiring.\n");
            sleep_ms(2000);
        }
    }

    while (true)
    {
        float gyro_x = 0.0f;
        float gyro_y = 0.0f;
        float gyro_z = 0.0f;

        if (mpu6050_read_gyro(&gyro_x, &gyro_y, &gyro_z))
        {
            printf("Gyro X: %8.3f dps | Gyro Y: %8.3f dps | Gyro Z: %8.3f dps\n",
                   gyro_x,
                   gyro_y,
                   gyro_z);
        }
        else
        {
            printf("ERROR: Failed to read gyro data.\n");
        }

        sleep_ms(250);
    }
}