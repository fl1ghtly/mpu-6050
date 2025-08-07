#pragma once
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <esp_check.h>
#include <esp_log.h>
#include <math.h>
#include <numbers>

namespace MPU_6050 {
	enum register_addr : const uint8_t {
		self_test_x = 0x0D,
		self_test_y = 0x0E,
		self_test_z = 0x0F,
		self_test_a = 0x10,
		smprt_div = 0x19,
		config = 0x1A,
		gyro_config = 0x1B,
		accel_config = 0x1C,
		fifo_en = 0x23,
		i2c_mst_ctrl = 0x24,
		i2c_slv0_addr = 0x25,
		i2c_slv0_reg = 0x26,
		i2c_slv0_ctrl = 0x27,
		i2c_slv1_addr = 0x28,
		i2c_slv1_reg = 0x29,
		i2c_slv1_ctrl = 0x2A,
		i2c_slv2_addr = 0x2B,
		i2c_slv2_reg = 0x2C,
		i2c_slv2_ctrl = 0x2D,
		i2c_slv3_addr = 0x2E,
		i2c_slv3_reg = 0x2F,
		i2c_slv3_ctrl = 0x30,
		i2c_slv4_addr = 0x31,
		i2c_slv4_reg = 0x32,
		i2c_slv4_do = 0x33,
		i2c_slv4_ctrl = 0x34,
		i2c_slv4_di = 0x35,
		i2c_mst_status = 0x36,
		int_pin_cfg = 0x37,
		int_enable = 0x38,
		int_status = 0x3A,
		accel_xout_h = 0x3B,
		accel_xout_l = 0x3C,
		accel_yout_h = 0x3D,
		accel_yout_l = 0x3E,
		accel_zout_h = 0x3F,
		accel_zout_l = 0x40,
		temp_out_h = 0x41,
		temp_out_l = 0x42,
		gyro_xout_h = 0x43,
		gyro_xout_l = 0x44,
		gyro_yout_h = 0x45,
		gyro_yout_l = 0x46,
		gyro_zout_h = 0x47,
		gyro_zout_l = 0x48,
		ext_sens_data_00 = 0x49,
		ext_sens_data_01 = 0x4A,
		ext_sens_data_02 = 0x4B,
		ext_sens_data_03 = 0x4C,
		ext_sens_data_04 = 0x4D,
		ext_sens_data_05 = 0x4E,
		ext_sens_data_06 = 0x4F,
		ext_sens_data_07 = 0x50,
		ext_sens_data_08 = 0x51,
		ext_sens_data_09 = 0x52,
		ext_sens_data_10 = 0x53,
		ext_sens_data_11 = 0x54,
		ext_sens_data_12 = 0x55,
		ext_sens_data_13 = 0x56,
		ext_sens_data_14 = 0x57,
		ext_sens_data_15 = 0x58,
		ext_sens_data_16 = 0x59,
		ext_sens_data_17 = 0x5A,
		ext_sens_data_18 = 0x5B,
		ext_sens_data_19 = 0x5C,
		ext_sens_data_20 = 0x5D,
		ext_sens_data_21 = 0x5E,
		ext_sens_data_22 = 0x5F,
		ext_sens_data_23 = 0x60,
		i2c_slv0_do = 0x63,
		i2c_slv1_do = 0x64,
		i2c_slv2_do = 0x65,
		i2c_slv3_do = 0x66,
		i2c_mst_delay_ctrl = 0x67,
		signal_path_reset = 0x68,
		user_ctrl = 0x6A,
		pwr_mgmt_1 = 0x6B,
		pwr_mgmt_2 = 0x6C,
		fifo_count_h = 0x72,
		fifo_count_l = 0x73,
		fifo_r_w = 0x74,
		who_am_i = 0x75,
	};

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
		struct bit {
			uint8_t b0 : 1;
			uint8_t b1 : 1;
			uint8_t b2 : 1;
			uint8_t b3 : 1;
			uint8_t b4 : 1;
			uint8_t b5 : 1;
			uint8_t b6 : 1;
			uint8_t b7 : 1;
		} bits;
		uint8_t byte;
	};
	
	struct device_config {
		AFS afs_sel;
		FS fs_sel;
	};
	
	struct acceleration {
		float x = 0.f; 
		float y = 0.f; 
		float z = 0.f;
	};
	
	struct gyroscope {
		float x = 0.f; 
		float y = 0.f; 
		float z = 0.f;
	};

	struct complimentary_angle {
		float x = 0.f; 
		float y = 0.f; 
		float z = 0.f;
	};

	struct acceleration_raw {
		int16_t x, y, z;
	};
	
	struct gyroscope_raw {
		int16_t x, y, z;
	};
	
	static constexpr uint8_t I2C_ADDR_0 = 0x68;
	static constexpr uint8_t I2C_ADDR_1 = 0x69;
	
	i2c_master_dev_handle_t device_create(i2c_master_bus_handle_t bus_handle, const uint8_t dev_addr, const uint32_t dev_speed);
	esp_err_t device_remove(i2c_master_dev_handle_t dev_handle);
	esp_err_t init(i2c_master_dev_handle_t dev_handle, device_config dev_cfg);
	esp_err_t read_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t* data, size_t len);
	esp_err_t get_acceleration(i2c_master_dev_handle_t dev_handle, acceleration* accel);
	esp_err_t get_rotation(i2c_master_dev_handle_t dev_handle, gyroscope* gyro);
	esp_err_t get_acceleration_raw(i2c_master_dev_handle_t dev_handle, acceleration_raw* accel);
	esp_err_t get_rotation_raw(i2c_master_dev_handle_t dev_handle, gyroscope_raw* gyro);
	esp_err_t get_temperature(i2c_master_dev_handle_t dev_handle, float* temp);
	esp_err_t get_who_am_i(i2c_master_dev_handle_t dev_handle, uint8_t* data);
	esp_err_t get_fifo_count(i2c_master_dev_handle_t dev_handle, uint8_t* count);
	esp_err_t write_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t byte);
	esp_err_t set_fifo_en(i2c_master_dev_handle_t dev_handle, uint8_t flags);
	esp_err_t set_sample_rate(i2c_master_dev_handle_t dev_handle, uint8_t smplrt_div);
	esp_err_t wake(i2c_master_dev_handle_t dev_handle);
	complimentary_angle complimentary_filter(const acceleration accel, const gyroscope gyro, const complimentary_angle angle, float timestep);
}