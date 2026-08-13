#include "protocol.h"

#include <string.h>

uint8_t urc_proto_crc8(const uint8_t * data, size_t len)
{
  uint8_t crc = 0x00;

  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x07);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }

  return crc;
}

static void put_le16(uint8_t * p, int16_t v)
{
  uint16_t u = (uint16_t)v;
  p[0] = (uint8_t)(u & 0xff);
  p[1] = (uint8_t)((u >> 8) & 0xff);
}

static int32_t get_le32(const uint8_t * p)
{
  uint32_t u =
    (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  return (int32_t)u;
}

void urc_proto_pack_cmd(uint8_t out[URC_FRAME_LEN], const urc_proto_cmd_t * cmd)
{
  memset(out, 0, URC_FRAME_LEN);
  out[0] = URC_SYNC_CMD;
  out[1] = cmd->cmd;
  out[2] = cmd->seq;
  for (int i = 0; i < 4; i++) {
    put_le16(&out[3 + (i * 2)], cmd->duty[i]);
  }
  memcpy(&out[11], cmd->payload, 8);
  out[19] = urc_proto_crc8(out, URC_FRAME_LEN - 1);
}

bool urc_proto_unpack_tlm(const uint8_t in[URC_FRAME_LEN], urc_proto_tlm_t * tlm)
{
  if (in[0] != URC_SYNC_TLM) {
    return false;
  }
  if (urc_proto_crc8(in, URC_FRAME_LEN - 1) != in[19]) {
    return false;
  }

  memset(tlm, 0, sizeof(*tlm));
  tlm->status = in[1];
  tlm->seq_echo = in[2];
  tlm->config_ack = (in[1] & URC_STATUS_CONFIG_ACK) != 0;

  if (tlm->config_ack) {
    tlm->cmd_echo = in[3];
    tlm->result = in[4];
    memcpy(tlm->cfg_payload, &in[5], 6);
  } else {
    for (int i = 0; i < 4; i++) {
      tlm->enc[i] = get_le32(&in[3 + (i * 4)]);
    }
  }

  return true;
}
