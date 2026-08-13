#ifndef URC_MOTOR_H
#define URC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "urc.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file urc_motor.h
 * @brief Brushed-DC motor + encoder API for the URC (ESP32-S3 → STM32G431 SPI).
 *
 * Four DRV8256P channels live on the STM32. This header is the controller-side
 * driver: you set duties and read encoders; a library-owned 100 Hz task keeps
 * the 20-byte full-duplex SPI link alive so the STM32 comms watchdog does not
 * coast the motors.
 *
 * Motor indices in this API are **1..4** (silkscreen M1–M4). Duty is the raw
 * protocol `int16`: −32768…+32767 = 100% reverse…forward. **0 = short-brake**,
 * not coast. There is no per-motor coast; the only coast is global driver
 * sleep (`urc_motor_sleep()`), which pulls shared nSLEEP.
 *
 * @section motor_example Bring-up
 *
 * @code{.c}
 * #include "urc_motor.h"
 *
 * static void on_motor_event(urc_motor_event_t event, void * user)
 * {
 *     (void) user;
 *     // Runs in the SPI task: return quickly, do not call blocking urc_motor_*.
 *     if (event == URC_MOTOR_EVENT_LINK_DEAD) {
 *         ESP_LOGW("app", "motor link dead");
 *     }
 * }
 *
 * void app_main(void)
 * {
 *     urc_motor_config_t cfg;
 *     urc_motor_config_default(&cfg);
 *     cfg.event_cb = on_motor_event;
 *
 *     ESP_ERROR_CHECK(urc_motor_init(&cfg));
 *
 *     urc_version_t fw;
 *     ESP_ERROR_CHECK(urc_motor_get_fw_version(&fw));
 *     ESP_LOGI("app", "STM32 firmware %u.%u.%u", fw.major, fw.minor, fw.patch);
 *
 *     ESP_ERROR_CHECK(urc_motor_set(1, 8192));   // ~25% forward on M1
 *     ESP_ERROR_CHECK(urc_motor_brake(2));       // same as urc_motor_set(2, 0)
 *
 *     urc_motor_telemetry_t tlm;
 *     ESP_ERROR_CHECK(urc_motor_get_telemetry(&tlm));
 *     ESP_LOGI("app", "M1 encoder %ld, age %lu ms",
 *              (long) tlm.encoder[0], (unsigned long) tlm.age_ms);
 *
 *     ESP_ERROR_CHECK(urc_motor_reset_encoder(1));
 *     ESP_ERROR_CHECK(urc_motor_sleep());        // all four drivers nSLEEP
 *     ESP_ERROR_CHECK(urc_motor_wake());
 *     ESP_ERROR_CHECK(urc_motor_deinit());
 * }
 * @endcode
 *
 * @section motor_threads Threading
 *
 * `urc_motor_set()` / `get_telemetry()` may be called from any task after
 * init, but **not from an ISR** and **not from @ref urc_motor_event_cb_t**
 * (that callback runs in the SPI task; blocking config calls would deadlock).
 * Only one config command (wake/sleep/reset/version) may be in flight.
 *
 * @section motor_link Link-dead
 *
 * After 500 ms of bad or missing telemetry the task transmits zero-duty
 * (brake) frames, **clears** the commanded duties, and fires
 * `URC_MOTOR_EVENT_LINK_DEAD`. `urc_motor_set()` then returns
 * `ESP_ERR_URC_LINK_DEAD` until `URC_MOTOR_EVENT_LINK_UP`. Recovery stays
 * braked until you command motors again. `urc_motor_get_telemetry()` still
 * succeeds and reports the last-good encoder snapshot plus `link_dead`.
 */

/** Number of motor / encoder channels on the URC. */
#define URC_MOTOR_COUNT 4

/** Smallest user-facing motor id (silkscreen M1). */
#define URC_MOTOR_ID_MIN 1

/** Largest user-facing motor id (silkscreen M4). */
#define URC_MOTOR_ID_MAX 4

/** Cyclic SPI rate. Not configurable — the STM32 watchdog is 500 ms. */
#define URC_MOTOR_CYCLE_HZ 100

/** Default SPI clock (protocol design point). */
#define URC_MOTOR_SPI_HZ_DEFAULT 10000000

/** ESP32-S3 GPIO: STM32 NSS (CS). */
#define URC_MOTOR_PIN_CS_DEFAULT 16

/** ESP32-S3 GPIO: PICO (ESP32 MOSI → STM32 MOSI). */
#define URC_MOTOR_PIN_PICO_DEFAULT 17

/** ESP32-S3 GPIO: SCK. */
#define URC_MOTOR_PIN_SCK_DEFAULT 18

/** ESP32-S3 GPIO: POCI (STM32 MISO → ESP32 MISO). */
#define URC_MOTOR_PIN_POCI_DEFAULT 21

/**
 * Default SPI host (`SPI2_HOST` on ESP32-S3). Numeric so this header does not
 * pull in `driver/spi_master.h`.
 */
#define URC_MOTOR_SPI_HOST_DEFAULT 1

/** Default `urc_motor_init()` timeout waiting for first telemetry + GET_VERSION. */
#define URC_MOTOR_INIT_TIMEOUT_MS_DEFAULT 1000

/** STM32 / controller link-dead window from the protocol. */
#define URC_MOTOR_WATCHDOG_MS 500

/**
 * Edge-triggered motor events. Delivered from the SPI task.
 */
typedef enum
{
  /** 500 ms of consecutive bad/missing telemetry. Commanded duties are now 0. */
  URC_MOTOR_EVENT_LINK_DEAD = 0,
  /** A valid telemetry frame arrived after @ref URC_MOTOR_EVENT_LINK_DEAD. */
  URC_MOTOR_EVENT_LINK_UP,
  /** STM32 `cmd_crc_error` status bit rose (it discarded our command). */
  URC_MOTOR_EVENT_STM32_CRC_ERROR,
  /** We discarded a telemetry frame (bad sync/CRC) after having been in sync. */
  URC_MOTOR_EVENT_TLM_CRC_ERROR,
} urc_motor_event_t;

/**
 * @param event  Edge that just occurred.
 * @param user   Pointer from @ref urc_motor_config_t.event_user.
 *
 * Must return quickly. Do not call blocking `urc_motor_*` functions.
 */
typedef void (*urc_motor_event_cb_t)(urc_motor_event_t event, void * user);

/** STM32 firmware version from `GET_VERSION`. */
typedef struct
{
  uint8_t major;
  uint8_t minor;
  uint8_t patch;
} urc_version_t;

/**
 * Last-good telemetry snapshot.
 *
 * `encoder[i]` is silkscreen motor `i + 1` (so `encoder[0]` is M1). Counts are
 * cumulative 4× quadrature ticks from the STM32, retained across CRC failures
 * and across one-frame config-ack slots that overlay the encoder fields.
 */
typedef struct
{
  int32_t encoder[URC_MOTOR_COUNT];
  uint8_t seq_echo;            /**< `seq` of the last command the STM32 accepted. */
  uint32_t age_ms;             /**< Time since that last-good frame. */
  bool link_dead;              /**< Controller-side 500 ms RX timeout is active. */
  bool stm32_watchdog_stopped; /**< STM32 status bit 0. */
  bool stm32_crc_error;        /**< STM32 status bit 1 on the last-good frame. */
} urc_motor_telemetry_t;

/**
 * SPI bring-up. Fill with @ref urc_motor_config_default and override as needed.
 *
 * `spi_host` is an ESP-IDF `spi_host_device_t` value (`SPI2_HOST` == 1).
 */
typedef struct
{
  int spi_host;
  int pin_sck;
  int pin_pico;
  int pin_poci;
  int pin_cs;
  int spi_clock_hz;
  uint32_t init_timeout_ms;
  urc_motor_event_cb_t event_cb; /**< Optional; NULL disables callbacks. */
  void * event_user;
} urc_motor_config_t;

/**
 * @brief Write PCB defaults into @p cfg (pins 16/17/18/21, 10 MHz, SPI2, 1 s init).
 *
 * @param cfg  Out; must not be NULL.
 *
 * @code{.c}
 * urc_motor_config_t cfg;
 * urc_motor_config_default(&cfg);
 * cfg.init_timeout_ms = 3000;
 * ESP_ERROR_CHECK(urc_motor_init(&cfg));
 * @endcode
 */
void urc_motor_config_default(urc_motor_config_t * cfg);

/**
 * @brief Start SPI, spawn the 100 Hz task, wait for telemetry, then GET_VERSION.
 *
 * Drivers on the STM32 boot awake. This call does not send `SET_ENABLE`.
 * Double-init returns `ESP_ERR_INVALID_STATE`.
 *
 * @param cfg  NULL means @ref urc_motor_config_default.
 * @return
 *   - `ESP_OK`
 *   - `ESP_ERR_INVALID_STATE` if already initialized
 *   - `ESP_ERR_INVALID_ARG` if pins/clock/host are unusable
 *   - `ESP_ERR_URC_TIMEOUT` if the STM32 never answered
 *   - `ESP_ERR_URC_BAD_CMD` / `ESP_ERR_URC_BAD_PAYLOAD` if GET_VERSION failed
 *   - SPI / FreeRTOS errors from the IDF
 */
esp_err_t urc_motor_init(const urc_motor_config_t * cfg);

/**
 * @brief Stop the SPI task and release the bus.
 *
 * Safe to call if init failed part-way. After this, @ref urc_motor_init may
 * be called again.
 */
esp_err_t urc_motor_deinit(void);

/**
 * @brief Set one motor's duty (raw protocol counts).
 *
 * @param id    1..4
 * @param duty  −32768…+32767. `0` short-brakes that channel.
 * @return `ESP_ERR_URC_LINK_DEAD` if the link is down (duties stay 0).
 *
 * @code{.c}
 * urc_motor_set(1,  32767);  // full forward
 * urc_motor_set(1, -16384);  // half reverse
 * urc_motor_set(1,  0);      // brake
 * @endcode
 */
esp_err_t urc_motor_set(uint8_t id, int16_t duty);

/**
 * @brief Short-brake one motor. Equivalent to `urc_motor_set(id, 0)`.
 */
esp_err_t urc_motor_brake(uint8_t id);

/**
 * @brief Copy the last-good encoder/status snapshot.
 *
 * Succeeds while link-dead; inspect @ref urc_motor_telemetry_t.link_dead and
 * @ref urc_motor_telemetry_t.age_ms.
 *
 * @code{.c}
 * urc_motor_telemetry_t tlm;
 * if (urc_motor_get_telemetry(&tlm) == ESP_OK && !tlm.link_dead) {
 *     int32_t m3 = tlm.encoder[2];  // motor 3
 * }
 * @endcode
 */
esp_err_t urc_motor_get_telemetry(urc_motor_telemetry_t * out);

/**
 * @brief Cached STM32 firmware version from init (or the last successful query).
 *
 * Does not touch SPI. Valid after a successful @ref urc_motor_init.
 */
esp_err_t urc_motor_get_fw_version(urc_version_t * out);

/**
 * @brief Wake all four DRV8256P drivers (SET_ENABLE = 1). Blocks for the ACK.
 *
 * ~1 ms wake time is handled on the STM32. Idempotent if already awake.
 */
esp_err_t urc_motor_wake(void);

/**
 * @brief Sleep all four drivers (SET_ENABLE = 0, shared nSLEEP). Blocks for ACK.
 *
 * Subsequent cyclic frames still carry duties; duty 0 is brake (IN high), which
 * can wake the DRV8256P via input activity. Brake or keep duties at 0 if you
 * need the drivers to stay asleep — a protocol limitation, not a library one.
 */
esp_err_t urc_motor_sleep(void);

/**
 * @brief Reset one encoder count to 0. @p id is 1..4. Blocks for ACK.
 */
esp_err_t urc_motor_reset_encoder(uint8_t id);

/**
 * @brief Reset all four encoder counts. Blocks for ACK.
 */
esp_err_t urc_motor_reset_encoders_all(void);

#ifdef __cplusplus
}
#endif

#endif  // URC_MOTOR_H
