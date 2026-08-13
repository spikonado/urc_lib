#ifndef URC_H
#define URC_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file urc.h
 * @brief Common types and error codes for the URC ESP-IDF component.
 *
 * This component drives the Spikonado Universal Robot Controller from the
 * ESP32-S3. Motors talk to the STM32G431 over the cyclic SPI link; servos and
 * LiDAR will land in sibling headers later (`urc_servo.h`, `urc_lidar.h`).
 *
 * Include `urc_motor.h` for the motor API. This header is the shared error
 * space for every subsystem.
 */

/** Base for URC-specific `esp_err_t` values (does not collide with IDF ranges). */
#define ESP_ERR_URC_BASE 0x11900

/** Subsystem has not been initialized, or has been deinitialized. */
#define ESP_ERR_URC_NOT_READY (ESP_ERR_URC_BASE + 1)

/** SPI telemetry has been missing or corrupt for ≥ 500 ms. */
#define ESP_ERR_URC_LINK_DEAD (ESP_ERR_URC_BASE + 2)

/** Timed out waiting for STM32 telemetry or a config response. */
#define ESP_ERR_URC_TIMEOUT (ESP_ERR_URC_BASE + 3)

/** A config command is already in flight. */
#define ESP_ERR_URC_BUSY (ESP_ERR_URC_BASE + 4)

/** STM32 rejected the config command byte. */
#define ESP_ERR_URC_BAD_CMD (ESP_ERR_URC_BASE + 5)

/** STM32 rejected the config payload. */
#define ESP_ERR_URC_BAD_PAYLOAD (ESP_ERR_URC_BASE + 6)

/**
 * @brief Convert an `ESP_ERR_URC_*` code to a static string.
 *
 * Unknown codes (including ordinary ESP-IDF errors) return `"UNKNOWN"`.
 */
const char * urc_err_to_name(esp_err_t err);

#ifdef __cplusplus
}
#endif

#endif  // URC_H
