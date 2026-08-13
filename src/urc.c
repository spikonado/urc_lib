#include "urc.h"

const char * urc_err_to_name(esp_err_t err)
{
  switch (err) {
    case ESP_ERR_URC_NOT_READY:
      return "ESP_ERR_URC_NOT_READY";
    case ESP_ERR_URC_LINK_DEAD:
      return "ESP_ERR_URC_LINK_DEAD";
    case ESP_ERR_URC_TIMEOUT:
      return "ESP_ERR_URC_TIMEOUT";
    case ESP_ERR_URC_BUSY:
      return "ESP_ERR_URC_BUSY";
    case ESP_ERR_URC_BAD_CMD:
      return "ESP_ERR_URC_BAD_CMD";
    case ESP_ERR_URC_BAD_PAYLOAD:
      return "ESP_ERR_URC_BAD_PAYLOAD";
    default:
      return "UNKNOWN";
  }
}
