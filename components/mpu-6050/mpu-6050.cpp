#include "mpu-6050.h"

static constexpr char* TAG = "MPU-6050";

i2c_master_dev_handle_t MPU_6050::device_create(i2c_master_bus_handle_t bus_handle, const uint8_t dev_addr, const uint32_t dev_speed) {
	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = dev_addr,
		.scl_speed_hz = dev_speed,
	};

	i2c_master_dev_handle_t dev_handle;

	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle));

	return dev_handle;
}

esp_err_t MPU_6050::device_remove(i2c_master_dev_handle_t dev_handle) {
	return i2c_master_bus_rm_device(dev_handle);
}

esp_err_t MPU_6050::init(i2c_master_dev_handle_t dev_handle, device_config dev_cfg) {
	static constexpr uint8_t accel_config_reg = 0x1C;
	// Set in ACCEL_CONFIG Register (0x1C) the AFS_SEL value
	uint8_t a_write_buf[2] = {
		accel_config_reg, 
		static_cast<uint8_t>(dev_cfg.afs_sel << 3)
	};
	// Write to the ACCEL_CONFIG register
	auto status = i2c_master_transmit(
		dev_handle, 
		a_write_buf, 
		sizeof(a_write_buf), 
		200
	);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to set acceleration config");

	static constexpr uint8_t gyro_config_reg = 0x1B;
	// Set in GYRO_CONFIG Register (0x1B) the FS_SEL value
	uint8_t g_write_buf[2] = {
		gyro_config_reg, 
		static_cast<uint8_t>(dev_cfg.fs_sel << 3)
	};
	// Write to the GYRO_CONFIG register
	status = i2c_master_transmit(
		dev_handle, 
		g_write_buf, 
		sizeof(g_write_buf), 
		200
	);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to set gyroscope config");

	return status;
}

esp_err_t MPU_6050::read_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t* data, size_t len) {
	return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, 200);
}

esp_err_t MPU_6050::get_acceleration(i2c_master_dev_handle_t dev_handle, acceleration* accel) {
	// ACCEL_XOUT_H reg
	static constexpr uint8_t read_reg = 0x3B;
	uint8_t data[6] = {0};

	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = i2c_master_transmit_receive(dev_handle, &read_reg, 1, data, 2, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read acceleration data");
	
	accel->x = (data[0] << 8) | data[1];
	accel->y = (data[2] << 8) | data[3];
	accel->z = (data[4] << 8) | data[5];
	
	return status;
}

esp_err_t MPU_6050::get_rotation(i2c_master_dev_handle_t dev_handle, rotation* rot) {
	// GYRO_XOUT_H reg
	static constexpr uint8_t read_reg = 0x43;
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = i2c_master_transmit_receive(dev_handle, &read_reg, 1, data, 6, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read gyroscope data");

	rot->x = (data[0] << 8) | data[1];
	rot->y = (data[2] << 8) | data[3];
	rot->z = (data[4] << 8) | data[5];
	
	return status;
}

esp_err_t MPU_6050::get_who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data) {
	return read_reg(dev_handle, who_am_i, data, 1);
}

esp_err_t MPU_6050::set_fifo(i2c_master_dev_handle_t dev_handle, register_field flags) {
	static constexpr uint8_t fifo_en_reg = 0x23;
	uint8_t write_buf[2] = {fifo_en_reg, flags.byte};
	return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), 200);
}

esp_err_t MPU_6050::get_fifo_count(i2c_master_dev_handle_t dev_handle, uint8_t* count) {
	static constexpr uint8_t fifo_count_reg = 0x72;
	uint8_t data[2] = {0};

	auto status = i2c_master_transmit_receive(dev_handle, &fifo_count_reg, 1, data, 2, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read FIFO Count register");

	*count = (data[0] << 8) | data[1];

	return status;
}

esp_err_t MPU_6050::wake(i2c_master_dev_handle_t dev_handle) {
	uint8_t write_buf[2] = {0x6B, 0};
	return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), 200);
}