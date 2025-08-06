#include "mpu-6050.h"

static constexpr char* TAG = "MPU-6050";

i2c_master_dev_handle_t mpu6050_device_create(i2c_master_bus_handle_t bus_handle, const uint8_t dev_addr, const uint32_t dev_speed) {
	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = dev_addr,
		.scl_speed_hz = dev_speed,
	};

	i2c_master_dev_handle_t dev_handle;

	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle));

	return dev_handle;
}

esp_err_t mpu6050_device_remove(i2c_master_dev_handle_t dev_handle) {
	return i2c_master_bus_rm_device(dev_handle);
}

esp_err_t mpu6050_init(i2c_master_dev_handle_t dev_handle, mpu6050_device_config dev_cfg) {
	// Set in ACCEL_CONFIG Register (0x1C) the AFS_SEL value
	uint8_t accel_config_reg = 0x1C | dev_cfg.afs_sel;
	// Write to the ACCEL_CONFIG register
	auto status = i2c_master_transmit(dev_handle, &accel_config_reg, 1, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to set acceleration config");

	// Set in GYRO_CONFIG Register (0x1B) the FS_SEL value
	uint8_t gyro_config_reg = 0x1B | dev_cfg.fs_sel;
	// Write to the GYRO_CONFIG register
	status = i2c_master_transmit(dev_handle, &gyro_config_reg, 1, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to set gyroscope config");

	return status;
}

esp_err_t mpu6050_get_acceleration(i2c_master_dev_handle_t dev_handle, acceleration* accel) {
	// ACCEL_XOUT_H reg
	constexpr uint8_t read_reg = 0x3B;
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = i2c_master_transmit_receive(dev_handle, &read_reg, 1, data, 6, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read acceleration data");
	ESP_LOGI(TAG, "X 0x%X%X", data[0], data[1]);
	accel->x = (data[0] << 8) | data[1];
	accel->y = (data[2] << 8) | data[3];
	accel->z = (data[4] << 8) | data[5];
	
	return status;
}

esp_err_t mpu6050_get_rotation(i2c_master_dev_handle_t dev_handle, rotation* rot) {
	// GYRO_XOUT_H reg
	constexpr uint8_t read_reg = 0x43;
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = i2c_master_transmit_receive(dev_handle, &read_reg, 1, data, 6, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read gyroscope data");

	rot->x = (data[0] << 8) | data[1];
	rot->y = (data[2] << 8) | data[3];
	rot->z = (data[4] << 8) | data[5];
	
	return status;
}

esp_err_t mpu6050_who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data) {
	static constexpr uint8_t who_am_i_reg = 0x75;
	return i2c_master_transmit_receive(dev_handle, &who_am_i_reg, 1, data, 1, 200);
}