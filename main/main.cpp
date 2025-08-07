#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include "mpu-6050.h"

static constexpr char* TAG = "Main";

extern "C" void app_main(void) {
	i2c_master_bus_config_t i2c_mst_config = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = GPIO_NUM_21,
		.scl_io_num = GPIO_NUM_22,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
	};

	i2c_master_bus_handle_t bus_handle;
	ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_mst_config, &bus_handle));

	auto mpu_handle = MPU_6050::device_create(bus_handle, MPU_6050::I2C_ADDR_0, 400 * 1000);

	MPU_6050::device_config mpu_cfg = {
		.afs_sel = MPU_6050::AFS_SEL_2G,
		.fs_sel = MPU_6050::FS_SEL_250,
	};
	ESP_ERROR_CHECK(MPU_6050::init(mpu_handle, mpu_cfg));
	ESP_ERROR_CHECK(MPU_6050::wake(mpu_handle));

	MPU_6050::acceleration a;
	MPU_6050::gyroscope g;
	
	while (true) {
		ESP_ERROR_CHECK(MPU_6050::get_acceleration(mpu_handle, &a));
		ESP_ERROR_CHECK(MPU_6050::get_rotation(mpu_handle, &g));
	
		ESP_LOGI(TAG, "Accel: (%f, %f, %f)", a.x, a.y, a.x);
		ESP_LOGI(TAG, "Rot: (%f, %f, %f)", g.x, g.y, g.z);
		vTaskDelay(pdMS_TO_TICKS(250));
	}
}