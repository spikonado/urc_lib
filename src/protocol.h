#ifndef URC_PROTOCOL_PRIV_H
#define URC_PROTOCOL_PRIV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Wire format for docs/esp32_stm32_spi_protocol.md. Little-endian, 20-byte
 * frames. Kept free of ESP-IDF so host tests can compile this file with gcc.
 */

#define URC_FRAME_LEN 20

#define URC_SYNC_CMD 0xA5
#define URC_SYNC_TLM 0x5A

#define URC_CMD_CYCLIC 0x00
#define URC_CMD_GET_VERSION 0x01
#define URC_CMD_SET_ENABLE 0x02
#define URC_CMD_RESET_ENCODERS 0x03

#define URC_STATUS_WATCHDOG_STOPPED 0x01
#define URC_STATUS_CMD_CRC_ERROR 0x02
#define URC_STATUS_CONFIG_ACK 0x04

#define URC_RESULT_OK 0x00
#define URC_RESULT_BAD_CMD 0x01
#define URC_RESULT_BAD_PAYLOAD 0x02

typedef struct
{
  uint8_t cmd;
  uint8_t seq;
  int16_t duty[4];
  uint8_t payload[8];
} urc_proto_cmd_t;

typedef struct
{
  uint8_t status;
  uint8_t seq_echo;
  bool config_ack;
  int32_t enc[4];
  uint8_t cmd_echo;
  uint8_t result;
  uint8_t cfg_payload[6];
} urc_proto_tlm_t;

/** CRC-8/SMBus: poly 0x07, init 0x00, not reflected, xorout 0. */
uint8_t urc_proto_crc8(const uint8_t * data, size_t len);

void urc_proto_pack_cmd(uint8_t out[URC_FRAME_LEN], const urc_proto_cmd_t * cmd);

/**
 * Returns false if sync is wrong, or if CRC fails. On success, encoder fields
 * are only meaningful when `config_ack` is false.
 */
bool urc_proto_unpack_tlm(const uint8_t in[URC_FRAME_LEN], urc_proto_tlm_t * tlm);

#endif /* URC_PROTOCOL_PRIV_H */
