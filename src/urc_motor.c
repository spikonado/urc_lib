#include "urc_motor.h"

#include <string.h>

#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "protocol.h"

static const char * TAG = "urc_motor";

#define TASK_STACK 4096
#define TASK_PRIO 6
#define CFG_TIMEOUT_MS 500
#define CYCLE_PERIOD_MS (1000 / URC_MOTOR_CYCLE_HZ)

typedef enum
{
  STATE_IDLE = 0,
  STATE_STARTING,
  STATE_READY,
} motor_state_t;

typedef struct
{
  uint8_t cmd;
  uint8_t payload[8];
  uint8_t result;
  uint8_t resp[6];
  bool pending_tx;
  bool waiting_rx;
} cfg_op_t;

static portMUX_TYPE s_spinlock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_cfg_mutex;
static SemaphoreHandle_t s_cfg_done;
static SemaphoreHandle_t s_first_frame;
static SemaphoreHandle_t s_task_done;
static TaskHandle_t s_task;
static spi_device_handle_t s_spi;
static spi_host_device_t s_spi_host;
static bool s_bus_inited;
static bool s_device_added;

static motor_state_t s_state;
static volatile bool s_stop;
static urc_motor_config_t s_cfg;
static int16_t s_duty[URC_MOTOR_COUNT];
static urc_motor_telemetry_t s_tlm;
static urc_version_t s_fw;
static bool s_have_fw;
static bool s_link_dead;
static bool s_got_valid;
static bool s_events_enabled;
static bool s_in_tlm_error;
static uint8_t s_last_status;
static uint8_t s_seq;
static int64_t s_last_good_us;
static cfg_op_t s_cfg_op;

static WORD_ALIGNED_ATTR uint8_t s_tx[URC_FRAME_LEN];
static WORD_ALIGNED_ATTR uint8_t s_rx[URC_FRAME_LEN];
static uint8_t s_last_rx[URC_FRAME_LEN];
static uint32_t s_probe_frames;
static uint32_t s_probe_spi_err;
static uint32_t s_probe_all_00;
static uint32_t s_probe_all_ff;
static uint32_t s_probe_bad_sync;
static uint32_t s_probe_bad_crc;

static bool motor_id_ok(uint8_t id) { return id >= URC_MOTOR_ID_MIN && id <= URC_MOTOR_ID_MAX; }

void urc_motor_config_default(urc_motor_config_t * cfg)
{
  if (cfg == NULL) {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->spi_host = URC_MOTOR_SPI_HOST_DEFAULT;
  cfg->pin_sck = URC_MOTOR_PIN_SCK_DEFAULT;
  cfg->pin_pico = URC_MOTOR_PIN_PICO_DEFAULT;
  cfg->pin_poci = URC_MOTOR_PIN_POCI_DEFAULT;
  cfg->pin_cs = URC_MOTOR_PIN_CS_DEFAULT;
  cfg->spi_clock_hz = URC_MOTOR_SPI_HZ_DEFAULT;
  cfg->init_timeout_ms = URC_MOTOR_INIT_TIMEOUT_MS_DEFAULT;
}

static esp_err_t map_cfg_result(uint8_t result)
{
  switch (result) {
    case URC_RESULT_OK:
      return ESP_OK;
    case URC_RESULT_BAD_CMD:
      return ESP_ERR_URC_BAD_CMD;
    case URC_RESULT_BAD_PAYLOAD:
      return ESP_ERR_URC_BAD_PAYLOAD;
    default:
      return ESP_FAIL;
  }
}

static bool buf_all(const uint8_t * buf, uint8_t value)
{
  for (int i = 0; i < URC_FRAME_LEN; i++) {
    if (buf[i] != value) {
      return false;
    }
  }
  return true;
}

static void probe_rx(esp_err_t spi_err, bool valid)
{
  if (s_state != STATE_STARTING) {
    return;
  }

  s_probe_frames++;
  memcpy(s_last_rx, s_rx, URC_FRAME_LEN);

  if (spi_err != ESP_OK) {
    s_probe_spi_err++;
  } else if (buf_all(s_rx, 0x00)) {
    s_probe_all_00++;
  } else if (buf_all(s_rx, 0xFF)) {
    s_probe_all_ff++;
  } else if (s_rx[0] != URC_SYNC_TLM) {
    s_probe_bad_sync++;
  } else if (!valid) {
    s_probe_bad_crc++;
  }

  if (valid) {
    return;
  }

  /* First few frames plus a periodic sample so the monitor is readable. */
  if (s_probe_frames > 4 && (s_probe_frames % 25) != 0) {
    return;
  }

  ESP_LOGW(
    TAG, "init rx #%lu spi=%s byte0=0x%02x", (unsigned long)s_probe_frames,
    esp_err_to_name(spi_err), s_rx[0]);
  ESP_LOG_BUFFER_HEX_LEVEL(TAG, s_rx, URC_FRAME_LEN, ESP_LOG_WARN);
}

static void log_init_timeout(uint32_t timeout_ms)
{
  ESP_LOGE(
    TAG,
    "no valid STM32 telemetry in %lu ms (%lu frames: spi_err=%lu all_00=%lu "
    "all_ff=%lu bad_sync=%lu bad_crc=%lu)",
    (unsigned long)timeout_ms, (unsigned long)s_probe_frames, (unsigned long)s_probe_spi_err,
    (unsigned long)s_probe_all_00, (unsigned long)s_probe_all_ff, (unsigned long)s_probe_bad_sync,
    (unsigned long)s_probe_bad_crc);
  ESP_LOGE(TAG, "last rx:");
  ESP_LOG_BUFFER_HEX_LEVEL(TAG, s_last_rx, URC_FRAME_LEN, ESP_LOG_ERROR);

  if (s_probe_all_ff == s_probe_frames && s_probe_frames > 0) {
    ESP_LOGE(
      TAG,
      "MISO stuck 0xFF: STM32 is not driving POCI. Wrong/missing firmware, "
      "STM32 not running, or SPI pin/host mismatch.");
  } else if (s_probe_all_00 == s_probe_frames && s_probe_frames > 0) {
    ESP_LOGE(
      TAG,
      "MISO stuck 0x00: POCI held low. STM32 not in SPI peripheral mode, or "
      "wrong firmware.");
  } else if (s_probe_bad_sync > 0 && s_probe_all_ff == 0 && s_probe_all_00 == 0) {
    ESP_LOGE(
      TAG,
      "Got data but no 0x5A sync. Wiring/mode/clock, or firmware that is not "
      "the URC SPI protocol.");
  }
}

static void fire_event(urc_motor_event_t event)
{
  urc_motor_event_cb_t cb;
  void * user;

  if (!s_events_enabled) {
    return;
  }
  cb = s_cfg.event_cb;
  user = s_cfg.event_user;
  if (cb == NULL) {
    return;
  }
  cb(event, user);
}

static void process_rx(const urc_proto_tlm_t * tlm, bool valid)
{
  const int64_t now = esp_timer_get_time();
  urc_motor_event_t events[4];
  int n_events = 0;

  taskENTER_CRITICAL(&s_spinlock);

  if (valid) {
    s_in_tlm_error = false;
    s_last_good_us = now;
    s_tlm.seq_echo = tlm->seq_echo;
    s_tlm.stm32_watchdog_stopped = (tlm->status & URC_STATUS_WATCHDOG_STOPPED) != 0;
    s_tlm.stm32_crc_error = (tlm->status & URC_STATUS_CMD_CRC_ERROR) != 0;
    if (!tlm->config_ack) {
      memcpy(s_tlm.encoder, tlm->enc, sizeof(s_tlm.encoder));
    }

    if (s_cfg_op.waiting_rx && tlm->config_ack && tlm->cmd_echo == s_cfg_op.cmd) {
      s_cfg_op.result = tlm->result;
      memcpy(s_cfg_op.resp, tlm->cfg_payload, sizeof(s_cfg_op.resp));
      s_cfg_op.waiting_rx = false;
      taskEXIT_CRITICAL(&s_spinlock);
      xSemaphoreGive(s_cfg_done);
      taskENTER_CRITICAL(&s_spinlock);
    }

    if ((tlm->status & URC_STATUS_CMD_CRC_ERROR) && !(s_last_status & URC_STATUS_CMD_CRC_ERROR)) {
      events[n_events++] = URC_MOTOR_EVENT_STM32_CRC_ERROR;
    }
    s_last_status = tlm->status;

    if (!s_got_valid) {
      s_got_valid = true;
      taskEXIT_CRITICAL(&s_spinlock);
      xSemaphoreGive(s_first_frame);
      taskENTER_CRITICAL(&s_spinlock);
    }

    if (s_link_dead) {
      s_link_dead = false;
      s_tlm.link_dead = false;
      events[n_events++] = URC_MOTOR_EVENT_LINK_UP;
    }
  } else {
    if (s_got_valid && !s_in_tlm_error) {
      s_in_tlm_error = true;
      events[n_events++] = URC_MOTOR_EVENT_TLM_CRC_ERROR;
    }
    if (
      s_got_valid && !s_link_dead && s_events_enabled &&
      (now - s_last_good_us) >= ((int64_t)URC_MOTOR_WATCHDOG_MS * 1000)) {
      memset(s_duty, 0, sizeof(s_duty));
      s_link_dead = true;
      s_tlm.link_dead = true;
      events[n_events++] = URC_MOTOR_EVENT_LINK_DEAD;
    }
  }

  if (s_last_good_us != 0) {
    s_tlm.age_ms = (uint32_t)((now - s_last_good_us) / 1000);
  }

  taskEXIT_CRITICAL(&s_spinlock);

  for (int i = 0; i < n_events; i++) {
    fire_event(events[i]);
  }
}

static void motor_task(void * arg)
{
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(CYCLE_PERIOD_MS);

  (void)arg;

  while (!s_stop) {
    urc_proto_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    taskENTER_CRITICAL(&s_spinlock);
    cmd.seq = s_seq++;
    if (s_link_dead) {
      memset(cmd.duty, 0, sizeof(cmd.duty));
    } else {
      memcpy(cmd.duty, s_duty, sizeof(cmd.duty));
    }
    if (s_cfg_op.pending_tx) {
      cmd.cmd = s_cfg_op.cmd;
      memcpy(cmd.payload, s_cfg_op.payload, sizeof(cmd.payload));
      s_cfg_op.pending_tx = false;
      s_cfg_op.waiting_rx = true;
    } else {
      cmd.cmd = URC_CMD_CYCLIC;
    }
    taskEXIT_CRITICAL(&s_spinlock);

    urc_proto_pack_cmd(s_tx, &cmd);
    memset(s_rx, 0xEE, URC_FRAME_LEN);

    spi_transaction_t xfer = {
      .length = URC_FRAME_LEN * 8,
      .rxlength = URC_FRAME_LEN * 8,
      .tx_buffer = s_tx,
      .rx_buffer = s_rx,
    };
    esp_err_t err = spi_device_polling_transmit(s_spi, &xfer);

    urc_proto_tlm_t tlm;
    bool valid = false;
    if (err == ESP_OK) {
      valid = urc_proto_unpack_tlm(s_rx, &tlm);
    } else {
      ESP_LOGW(TAG, "SPI transmit failed: %s", esp_err_to_name(err));
    }
    probe_rx(err, valid);
    process_rx(valid ? &tlm : NULL, valid);

    vTaskDelayUntil(&last, period);
  }

  xSemaphoreGive(s_task_done);
  vTaskDelete(NULL);
}

static esp_err_t cfg_xfer(uint8_t cmd, const uint8_t payload[8], uint32_t timeout_ms)
{
  if (s_state != STATE_STARTING && s_state != STATE_READY) {
    return ESP_ERR_URC_NOT_READY;
  }
  if (xSemaphoreTake(s_cfg_mutex, 0) != pdTRUE) {
    return ESP_ERR_URC_BUSY;
  }

  taskENTER_CRITICAL(&s_spinlock);
  if (s_state == STATE_READY && s_link_dead) {
    taskEXIT_CRITICAL(&s_spinlock);
    xSemaphoreGive(s_cfg_mutex);
    return ESP_ERR_URC_LINK_DEAD;
  }
  s_cfg_op.cmd = cmd;
  memcpy(s_cfg_op.payload, payload, 8);
  s_cfg_op.pending_tx = true;
  s_cfg_op.waiting_rx = false;
  taskEXIT_CRITICAL(&s_spinlock);

  /* Drain a stale give from a previous timed-out transfer. */
  xSemaphoreTake(s_cfg_done, 0);

  if (xSemaphoreTake(s_cfg_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
    taskENTER_CRITICAL(&s_spinlock);
    s_cfg_op.pending_tx = false;
    s_cfg_op.waiting_rx = false;
    taskEXIT_CRITICAL(&s_spinlock);
    xSemaphoreGive(s_cfg_mutex);
    return ESP_ERR_URC_TIMEOUT;
  }

  uint8_t result;
  taskENTER_CRITICAL(&s_spinlock);
  result = s_cfg_op.result;
  if (cmd == URC_CMD_GET_VERSION && result == URC_RESULT_OK) {
    s_fw.major = s_cfg_op.resp[0];
    s_fw.minor = s_cfg_op.resp[1];
    s_fw.patch = s_cfg_op.resp[2];
    s_have_fw = true;
  }
  taskEXIT_CRITICAL(&s_spinlock);

  xSemaphoreGive(s_cfg_mutex);
  return map_cfg_result(result);
}

static void delete_sync(void)
{
  if (s_cfg_mutex != NULL) {
    vSemaphoreDelete(s_cfg_mutex);
    s_cfg_mutex = NULL;
  }
  if (s_cfg_done != NULL) {
    vSemaphoreDelete(s_cfg_done);
    s_cfg_done = NULL;
  }
  if (s_first_frame != NULL) {
    vSemaphoreDelete(s_first_frame);
    s_first_frame = NULL;
  }
  if (s_task_done != NULL) {
    vSemaphoreDelete(s_task_done);
    s_task_done = NULL;
  }
}

static esp_err_t spi_teardown(void)
{
  esp_err_t err = ESP_OK;

  if (s_device_added) {
    esp_err_t e = spi_bus_remove_device(s_spi);
    if (e != ESP_OK) {
      err = e;
    }
    s_spi = NULL;
    s_device_added = false;
  }
  if (s_bus_inited) {
    esp_err_t e = spi_bus_free(s_spi_host);
    if (e != ESP_OK && err == ESP_OK) {
      err = e;
    }
    s_bus_inited = false;
  }
  return err;
}

esp_err_t urc_motor_deinit(void)
{
  if (s_state == STATE_IDLE && s_task == NULL && !s_bus_inited) {
    return ESP_OK;
  }

  s_events_enabled = false;
  s_stop = true;
  if (s_task != NULL && s_task_done != NULL) {
    if (xSemaphoreTake(s_task_done, pdMS_TO_TICKS(CYCLE_PERIOD_MS * 4)) != pdTRUE) {
      ESP_LOGW(TAG, "SPI task did not exit; deleting");
      vTaskDelete(s_task);
    }
    s_task = NULL;
  }

  esp_err_t err = spi_teardown();
  delete_sync();

  memset(s_duty, 0, sizeof(s_duty));
  memset(&s_tlm, 0, sizeof(s_tlm));
  memset(&s_fw, 0, sizeof(s_fw));
  memset(&s_cfg_op, 0, sizeof(s_cfg_op));
  memset(s_last_rx, 0, sizeof(s_last_rx));
  s_probe_frames = 0;
  s_probe_spi_err = 0;
  s_probe_all_00 = 0;
  s_probe_all_ff = 0;
  s_probe_bad_sync = 0;
  s_probe_bad_crc = 0;
  s_have_fw = false;
  s_link_dead = false;
  s_got_valid = false;
  s_in_tlm_error = false;
  s_last_status = 0;
  s_seq = 0;
  s_last_good_us = 0;
  s_state = STATE_IDLE;
  s_stop = false;

  return err;
}

static esp_err_t validate_cfg(const urc_motor_config_t * cfg)
{
  if (cfg->spi_host != SPI2_HOST && cfg->spi_host != SPI3_HOST) {
    return ESP_ERR_INVALID_ARG;
  }
  if (cfg->pin_sck < 0 || cfg->pin_pico < 0 || cfg->pin_poci < 0 || cfg->pin_cs < 0) {
    return ESP_ERR_INVALID_ARG;
  }
  if (cfg->spi_clock_hz <= 0 || cfg->spi_clock_hz > 20000000) {
    return ESP_ERR_INVALID_ARG;
  }
  if (cfg->init_timeout_ms == 0) {
    return ESP_ERR_INVALID_ARG;
  }
  return ESP_OK;
}

esp_err_t urc_motor_init(const urc_motor_config_t * cfg)
{
  urc_motor_config_t local;

  if (s_state != STATE_IDLE) {
    return ESP_ERR_INVALID_STATE;
  }

  if (cfg == NULL) {
    urc_motor_config_default(&local);
  } else {
    local = *cfg;
  }

  esp_err_t err = validate_cfg(&local);
  if (err != ESP_OK) {
    return err;
  }

  s_cfg = local;
  s_spi_host = (spi_host_device_t)local.spi_host;
  s_stop = false;
  s_state = STATE_STARTING;

  s_cfg_mutex = xSemaphoreCreateMutex();
  s_cfg_done = xSemaphoreCreateBinary();
  s_first_frame = xSemaphoreCreateBinary();
  s_task_done = xSemaphoreCreateBinary();
  if (s_cfg_mutex == NULL || s_cfg_done == NULL || s_first_frame == NULL || s_task_done == NULL) {
    urc_motor_deinit();
    return ESP_ERR_NO_MEM;
  }

  spi_bus_config_t buscfg = {
    .mosi_io_num = local.pin_pico,
    .miso_io_num = local.pin_poci,
    .sclk_io_num = local.pin_sck,
    .quadwp_io_num = -1,
    .quadhd_io_num = -1,
    .max_transfer_sz = URC_FRAME_LEN,
    .flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS,
  };
  /* 20-byte frames fit in the SPI FIFO; DMA can pad clocks and break the
   * STM32 hardware-NSS 20-byte frame. */
  err = spi_bus_initialize(s_spi_host, &buscfg, SPI_DMA_DISABLED);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
    urc_motor_deinit();
    return err;
  }
  s_bus_inited = true;

  spi_device_interface_config_t devcfg = {
    .clock_speed_hz = local.spi_clock_hz,
    .mode = 0,
    .spics_io_num = local.pin_cs,
    .queue_size = 1,
    .command_bits = 0,
    .address_bits = 0,
    .dummy_bits = 0,
    /* Hold CS after the last clock so the STM32 can finish the final bit. */
    .cs_ena_posttrans = 4,
  };
  err = spi_bus_add_device(s_spi_host, &devcfg, &s_spi);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
    urc_motor_deinit();
    return err;
  }
  s_device_added = true;

  ESP_LOGI(
    TAG, "SPI host %d CS=%d SCK=%d PICO=%d POCI=%d %d Hz", local.spi_host, local.pin_cs,
    local.pin_sck, local.pin_pico, local.pin_poci, local.spi_clock_hz);

  BaseType_t ok = xTaskCreate(motor_task, "urc_motor", TASK_STACK, NULL, TASK_PRIO, &s_task);
  if (ok != pdPASS) {
    s_task = NULL;
    urc_motor_deinit();
    return ESP_ERR_NO_MEM;
  }

  if (xSemaphoreTake(s_first_frame, pdMS_TO_TICKS(local.init_timeout_ms)) != pdTRUE) {
    log_init_timeout(local.init_timeout_ms);
    urc_motor_deinit();
    return ESP_ERR_URC_TIMEOUT;
  }

  uint8_t payload[8] = {0};
  err = cfg_xfer(URC_CMD_GET_VERSION, payload, CFG_TIMEOUT_MS);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "GET_VERSION failed: %s", urc_err_to_name(err));
    urc_motor_deinit();
    return err;
  }

  s_events_enabled = true;
  s_state = STATE_READY;
  ESP_LOGI(TAG, "link up, STM32 firmware %u.%u.%u", s_fw.major, s_fw.minor, s_fw.patch);
  return ESP_OK;
}

esp_err_t urc_motor_set(uint8_t id, int16_t duty)
{
  if (!motor_id_ok(id)) {
    return ESP_ERR_INVALID_ARG;
  }

  taskENTER_CRITICAL(&s_spinlock);
  if (s_state != STATE_READY) {
    taskEXIT_CRITICAL(&s_spinlock);
    return ESP_ERR_URC_NOT_READY;
  }
  if (s_link_dead) {
    taskEXIT_CRITICAL(&s_spinlock);
    return ESP_ERR_URC_LINK_DEAD;
  }
  s_duty[id - 1] = duty;
  taskEXIT_CRITICAL(&s_spinlock);
  return ESP_OK;
}

esp_err_t urc_motor_brake(uint8_t id) { return urc_motor_set(id, 0); }

esp_err_t urc_motor_get_telemetry(urc_motor_telemetry_t * out)
{
  if (out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  taskENTER_CRITICAL(&s_spinlock);
  if (s_state != STATE_READY) {
    taskEXIT_CRITICAL(&s_spinlock);
    return ESP_ERR_URC_NOT_READY;
  }
  *out = s_tlm;
  if (s_last_good_us != 0) {
    out->age_ms = (uint32_t)((esp_timer_get_time() - s_last_good_us) / 1000);
  }
  out->link_dead = s_link_dead;
  taskEXIT_CRITICAL(&s_spinlock);
  return ESP_OK;
}

esp_err_t urc_motor_get_fw_version(urc_version_t * out)
{
  if (out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  taskENTER_CRITICAL(&s_spinlock);
  if (s_state != STATE_READY || !s_have_fw) {
    taskEXIT_CRITICAL(&s_spinlock);
    return ESP_ERR_URC_NOT_READY;
  }
  *out = s_fw;
  taskEXIT_CRITICAL(&s_spinlock);
  return ESP_OK;
}

esp_err_t urc_motor_wake(void)
{
  uint8_t payload[8] = {1, 0, 0, 0, 0, 0, 0, 0};
  return cfg_xfer(URC_CMD_SET_ENABLE, payload, CFG_TIMEOUT_MS);
}

esp_err_t urc_motor_sleep(void)
{
  uint8_t payload[8] = {0};
  return cfg_xfer(URC_CMD_SET_ENABLE, payload, CFG_TIMEOUT_MS);
}

esp_err_t urc_motor_reset_encoder(uint8_t id)
{
  if (!motor_id_ok(id)) {
    return ESP_ERR_INVALID_ARG;
  }
  uint8_t payload[8] = {0};
  payload[0] = (uint8_t)(1u << (id - 1));
  return cfg_xfer(URC_CMD_RESET_ENCODERS, payload, CFG_TIMEOUT_MS);
}

esp_err_t urc_motor_reset_encoders_all(void)
{
  uint8_t payload[8] = {0x0F};
  return cfg_xfer(URC_CMD_RESET_ENCODERS, payload, CFG_TIMEOUT_MS);
}
