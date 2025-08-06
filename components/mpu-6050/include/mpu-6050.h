#pragma once
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <esp_check.h>
#include <esp_log.h>

enum MPU6050_AFS {
	AFS_SEL_2G = 0,
	AFS_SEL_4G = 1,
	AFS_SEL_8G = 2,
	AFS_SEL_16G = 3,
};

enum MPU6050_FS {
	FS_SEL_250 = 0,
	FS_SEL_500 = 1,
	FS_SEL_1000 = 2,
	FS_SEL_2000 = 3,
};

struct mpu6050_device_config {
	MPU6050_AFS afs_sel;
	MPU6050_FS fs_sel;
};

struct acceleration {
	int16_t x, y, z;
};

struct rotation {
	int16_t x, y, z;
};

static constexpr uint8_t MPU6050_I2C_ADDR_0 = 0x68;
static constexpr uint8_t MPU6050_I2C_ADDR_1 = 0x69;

i2c_master_dev_handle_t mpu6050_device_create(i2c_master_bus_handle_t bus_handle, const uint8_t dev_addr, const uint32_t dev_speed);
esp_err_t mpu6050_device_remove(i2c_master_dev_handle_t dev_handle);
esp_err_t mpu6050_init(i2c_master_dev_handle_t dev_handle, mpu6050_device_config dev_cfg);
esp_err_t mpu6050_get_acceleration(i2c_master_dev_handle_t dev_handle, acceleration* accel);
esp_err_t mpu6050_get_rotation(i2c_master_dev_handle_t dev_handle, rotation* rot);
esp_err_t mpu6050_who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data);