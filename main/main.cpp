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

	auto mpu_handle = mpu6050_device_create(bus_handle, MPU6050_I2C_ADDR_0, 400 * 1000);

	mpu6050_device_config mpu_cfg = {
		.afs_sel = AFS_SEL_2G,
		.fs_sel = FS_SEL_250,
	};
	ESP_ERROR_CHECK(mpu6050_init(mpu_handle, mpu_cfg));
	
	acceleration a;
	rotation r;
	uint8_t who;
	while (true) {
		ESP_ERROR_CHECK(mpu6050_get_acceleration(mpu_handle, &a));
		// ESP_ERROR_CHECK(mpu6050_get_rotation(mpu_handle, &r));
	
		// ESP_LOGI(TAG, "Accel: (%d, %d, %d)", a.x, a.y, a.x);
		// ESP_LOGI(TAG, "Rot: (%d, %d, %d)", r.x, r.y, r.z);
		vTaskDelay(pdMS_TO_TICKS(250));
	}
}