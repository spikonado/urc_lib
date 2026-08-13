/**
 * @file main.c
 * @brief Minimal URC motor bring-up on the ESP32-S3.
 *
 * Initializes the 100 Hz SPI link, prints the STM32 firmware version, then
 * runs M1 and M2 forward at 50% duty continuously, logging encoders.
 */

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "urc_motor.h"

static const char * TAG = "motor_basic";

static void on_motor_event(urc_motor_event_t event, void * user)
{
  (void)user;
  /* SPI-task context: log only, never call blocking urc_motor_* here. */
  switch (event) {
    case URC_MOTOR_EVENT_LINK_DEAD:
      ESP_LOGW(TAG, "event: link dead (duties cleared)");
      break;
    case URC_MOTOR_EVENT_LINK_UP:
      ESP_LOGI(TAG, "event: link up");
      break;
    case URC_MOTOR_EVENT_STM32_CRC_ERROR:
      ESP_LOGW(TAG, "event: STM32 discarded a command (CRC/sync)");
      break;
    case URC_MOTOR_EVENT_TLM_CRC_ERROR:
      ESP_LOGW(TAG, "event: discarded telemetry frame");
      break;
  }
}

void app_main(void)
{
  urc_motor_config_t cfg;
  urc_motor_config_default(&cfg);
  cfg.init_timeout_ms = 5000;
  cfg.event_cb = on_motor_event;

  ESP_LOGI(TAG, "waiting for STM32 on SPI (timeout %lu ms)", (unsigned long)cfg.init_timeout_ms);
  ESP_ERROR_CHECK(urc_motor_init(&cfg));

  urc_version_t fw;
  ESP_ERROR_CHECK(urc_motor_get_fw_version(&fw));
  ESP_LOGI(TAG, "STM32 firmware %u.%u.%u", fw.major, fw.minor, fw.patch);

  /* Raw protocol duty: 32767 is 100% forward, so 16384 is 50%. 0 is brake. */
  ESP_ERROR_CHECK(urc_motor_set(1, 16384));
  ESP_ERROR_CHECK(urc_motor_set(2, 16384));
  ESP_ERROR_CHECK(urc_motor_brake(3));
  ESP_ERROR_CHECK(urc_motor_brake(4));
  ESP_LOGI(TAG, "M1 and M2 running forward at 50%% duty");

  for (;;) {
    urc_motor_telemetry_t tlm;
    ESP_ERROR_CHECK(urc_motor_get_telemetry(&tlm));
    ESP_LOGI(
      TAG, "enc M1..M4 = %ld %ld %ld %ld  age=%lu ms  link_dead=%d  stm32_wd=%d",
      (long)tlm.encoder[0], (long)tlm.encoder[1], (long)tlm.encoder[2], (long)tlm.encoder[3],
      (unsigned long)tlm.age_ms, tlm.link_dead, tlm.stm32_watchdog_stopped);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}
