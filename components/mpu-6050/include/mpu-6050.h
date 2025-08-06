#pragma once
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <esp_check.h>
#include <esp_log.h>

namespace MPU_6050 {
	enum AFS {
		AFS_SEL_2G = 0,
		AFS_SEL_4G = 1,
		AFS_SEL_8G = 2,
		AFS_SEL_16G = 3,
	};
	
	enum FS {
		FS_SEL_250 = 0,
		FS_SEL_500 = 1,
		FS_SEL_1000 = 2,
		FS_SEL_2000 = 3,
	};
	
	union register_field {
		struct bits {
			uint8_t b0 : 1;
			uint8_t b1 : 1;
			uint8_t b2 : 1;
			uint8_t b3 : 1;
			uint8_t b4 : 1;
			uint8_t b5 : 1;
			uint8_t b6 : 1;
			uint8_t b7 : 1;
		};
		uint8_t byte;
	};
	
	struct device_config {
		AFS afs_sel;
		FS fs_sel;
	};
	
	struct acceleration {
		int16_t x, y, z;
	};
	
	struct rotation {
		int16_t x, y, z;
	};
	
	static constexpr uint8_t I2C_ADDR_0 = 0x68;
	static constexpr uint8_t I2C_ADDR_1 = 0x69;
	
	i2c_master_dev_handle_t device_create(i2c_master_bus_handle_t bus_handle, const uint8_t dev_addr, const uint32_t dev_speed);
	esp_err_t device_remove(i2c_master_dev_handle_t dev_handle);
	esp_err_t init(i2c_master_dev_handle_t dev_handle, device_config dev_cfg);
	esp_err_t get_acceleration(i2c_master_dev_handle_t dev_handle, acceleration* accel);
	esp_err_t get_rotation(i2c_master_dev_handle_t dev_handle, rotation* rot);
	esp_err_t who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data);
	esp_err_t set_fifo(i2c_master_dev_handle_t dev_handle, register_field flags);
}