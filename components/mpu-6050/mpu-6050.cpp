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
	// Set in ACCEL_CONFIG Register (0x1C) the AFS_SEL value
	uint8_t a_write_buf[2] = {
		accel_config, 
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

	// Set in GYRO_CONFIG Register (0x1B) the FS_SEL value
	uint8_t g_write_buf[2] = {
		gyro_config, 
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
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = read_reg(dev_handle, accel_xout_h, data, 6);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read acceleration data");
	
	uint8_t accel_cfg;
	ESP_RETURN_ON_ERROR(read_reg(dev_handle, accel_config, &accel_cfg, 1), TAG, "Failed to read Acceleration config");
	// Get the AFS_SEL value
	uint8_t afs_sel = (accel_cfg & 0b00011000) >> 3;
	
	// Get the scaling factor for acceleration
	float scale;
	switch (afs_sel) {
		case 3:
			scale = 2048.f;
			break;
		case 2:
			scale = 4096.f;
			break;
		case 1:
			scale = 8192.f;
			break;
		default:
			scale = 16384.f;
			break;
	}
	
	// Combine the low and high registers in signed 16-bit int
	int16_t a_x = static_cast<int16_t>((data[0] << 8) | data[1]);
	int16_t a_y = static_cast<int16_t>((data[2] << 8) | data[3]);
	int16_t a_z = static_cast<int16_t>((data[4] << 8) | data[5]);

	accel->x = static_cast<float>(a_x) / scale;
	accel->y = static_cast<float>(a_y) / scale;
	accel->z = static_cast<float>(a_z) / scale;
	
	return status;
}

esp_err_t MPU_6050::get_rotation(i2c_master_dev_handle_t dev_handle, gyroscope* gyro) {
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = read_reg(dev_handle, gyro_xout_h, data, 6);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read gyroscope data");

	uint8_t gyro_cfg;
	ESP_RETURN_ON_ERROR(read_reg(dev_handle, gyro_config, &gyro_cfg, 1), TAG, "Failed to read gyro config");
	// Get the AFS_SEL value
	uint8_t fs_sel = (gyro_cfg & 0b00011000) >> 3;

	// Get the scaling factor for rotation
	float scale;
	switch (fs_sel) {
		case 3:
			scale = 16.4f;
			break;
		case 2:
			scale = 32.8f;
			break;
		case 1:
			scale = 65.5f;
			break;
		default:
			scale = 131.f;
			break;
	}

	// Combine the low and high registers in signed 16-bit int
	int16_t g_x = static_cast<int16_t>((data[0] << 8) | data[1]);
	int16_t g_y = static_cast<int16_t>((data[2] << 8) | data[3]);
	int16_t g_z = static_cast<int16_t>((data[4] << 8) | data[5]);

	gyro->x = static_cast<float>(g_x) / scale;
	gyro->y = static_cast<float>(g_y) / scale;
	gyro->z = static_cast<float>(g_z) / scale;
	
	return status;
}

esp_err_t MPU_6050::get_acceleration_raw(i2c_master_dev_handle_t dev_handle, acceleration_raw* accel) {
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = read_reg(dev_handle, accel_xout_h, data, 6);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read acceleration data");
	
	// Combine the low and high registers in signed 16-bit int
	int16_t a_x = static_cast<int16_t>((data[0] << 8) | data[1]);
	int16_t a_y = static_cast<int16_t>((data[2] << 8) | data[3]);
	int16_t a_z = static_cast<int16_t>((data[4] << 8) | data[5]);

	*accel = {a_x, a_y, a_z};

	return status;
}

esp_err_t MPU_6050::get_rotation_raw(i2c_master_dev_handle_t dev_handle, gyroscope_raw* gyro) {
	uint8_t data[6] = {0};
	// Read 6 bytes of acceleration data (2 bytes per axis)
	auto status = read_reg(dev_handle, gyro_xout_h, data, 6);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read gyroscope data");

	// Combine the low and high registers in signed 16-bit int
	int16_t g_x = static_cast<int16_t>((data[0] << 8) | data[1]);
	int16_t g_y = static_cast<int16_t>((data[2] << 8) | data[3]);
	int16_t g_z = static_cast<int16_t>((data[4] << 8) | data[5]);

	*gyro = {g_x, g_y, g_z};

	return status;
}

esp_err_t MPU_6050::get_temperature(i2c_master_dev_handle_t dev_handle, float* temp) {
	uint8_t data[2] = {0};
	auto status = read_reg(dev_handle, temp_out_h, data, 2);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read temperature register");

	// Combine low and high registers
	int16_t temp_out = static_cast<int16_t>((data[0] << 8) | data[1]);

	// Conversion to temperature in degrees C
	*temp = static_cast<float>(temp_out / 340.f + 36.53);

	return status;
}

esp_err_t MPU_6050::get_who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data) {
	return read_reg(dev_handle, who_am_i, data, 1);
}

esp_err_t MPU_6050::get_fifo_count(i2c_master_dev_handle_t dev_handle, uint8_t* count) {
	static constexpr uint8_t fifo_count_reg = 0x72;
	uint8_t data[2] = {0};
	
	auto status = i2c_master_transmit_receive(dev_handle, &fifo_count_reg, 1, data, 2, 200);
	ESP_RETURN_ON_ERROR(status, TAG, "Failed to read FIFO Count register");
	
	*count = (data[0] << 8) | data[1];
	
	return status;
}

esp_err_t MPU_6050::write_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t byte) {
	uint8_t write_buf[2] = {reg_addr, byte};
	return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), 200);
}

esp_err_t MPU_6050::set_fifo_en(i2c_master_dev_handle_t dev_handle, uint8_t flags) {
	return write_reg(dev_handle, fifo_en, flags);
}

esp_err_t MPU_6050::set_sample_rate(i2c_master_dev_handle_t dev_handle, uint8_t smplrt_div) {
	return write_reg(dev_handle, smprt_div, smplrt_div);
}

esp_err_t MPU_6050::wake(i2c_master_dev_handle_t dev_handle) {
	return write_reg(dev_handle, pwr_mgmt_1, 0);
}

MPU_6050::complimentary_angle MPU_6050::complimentary_filter(const acceleration accel, const gyroscope gyro, const complimentary_angle angle, float timestep) {
	// Calculate angle based on acceleration
	const float accel_angle[3] = {
		atan2f(accel.y, accel.z),
		atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)),
		0.f
	};

	static constexpr float deg2rad = std::numbers::pi_v<float> / 180.f;
	
	// Integrate to find the new gyro angle using angular velocity
	const float gyro_angle[3] = {
		angle.x + gyro.x * deg2rad * timestep,
		angle.y + gyro.y * deg2rad * timestep,
		angle.z + gyro.z * deg2rad * timestep
	};

	static constexpr float weight = 0.01f;

	// Calculate new angle using weighted sums of the gyro and accel angles
	const complimentary_angle new_angle = {
		weight * gyro_angle[0] + (1.f - weight) * accel_angle[0], 	
		weight * gyro_angle[1] + (1.f - weight) * accel_angle[1], 	
		weight * gyro_angle[2] + (1.f - weight) * accel_angle[2], 	
	};

	return new_angle;
}