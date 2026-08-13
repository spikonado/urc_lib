/*
 * Host tests for SPI frame pack/unpack and CRC-8/SMBus.
 *
 *     gcc -I src tests/test_protocol.c src/protocol.c -o tests/test_protocol
 *     ./tests/test_protocol
 */

#include <stdio.h>
#include <string.h>

#include "protocol.h"

static int g_fails;

#define EXPECT(cond)                                                  \
  do {                                                                \
    if (!(cond)) {                                                    \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      g_fails++;                                                      \
    }                                                                 \
  } while (0)

static void test_crc_smbus(void)
{
  const uint8_t msg[] = "123456789";
  EXPECT(urc_proto_crc8(msg, 9) == 0xF4);
  EXPECT(urc_proto_crc8(msg, 0) == 0x00);
}

static void test_pack_cmd(void)
{
  urc_proto_cmd_t cmd;
  uint8_t buf[URC_FRAME_LEN];

  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd = URC_CMD_CYCLIC;
  cmd.seq = 42;
  cmd.duty[0] = 32767;
  cmd.duty[1] = -1;
  cmd.duty[2] = 0;
  cmd.duty[3] = -32768;

  urc_proto_pack_cmd(buf, &cmd);

  EXPECT(buf[0] == URC_SYNC_CMD);
  EXPECT(buf[1] == URC_CMD_CYCLIC);
  EXPECT(buf[2] == 42);
  EXPECT(buf[3] == 0xFF && buf[4] == 0x7F); /* 32767 LE */
  EXPECT(buf[5] == 0xFF && buf[6] == 0xFF); /* -1 */
  EXPECT(buf[7] == 0x00 && buf[8] == 0x00);
  EXPECT(buf[9] == 0x00 && buf[10] == 0x80); /* -32768 */
  EXPECT(buf[19] == urc_proto_crc8(buf, URC_FRAME_LEN - 1));
}

static void fill_crc(uint8_t buf[URC_FRAME_LEN])
{
  buf[19] = urc_proto_crc8(buf, URC_FRAME_LEN - 1);
}

static void test_unpack_encoders(void)
{
  uint8_t buf[URC_FRAME_LEN];
  urc_proto_tlm_t tlm;

  memset(buf, 0, sizeof(buf));
  buf[0] = URC_SYNC_TLM;
  buf[1] = 0;
  buf[2] = 7;
  /* enc1 = 0x01020304 little-endian at offset 3 */
  buf[3] = 0x04;
  buf[4] = 0x03;
  buf[5] = 0x02;
  buf[6] = 0x01;
  fill_crc(buf);

  EXPECT(urc_proto_unpack_tlm(buf, &tlm) == true);
  EXPECT(tlm.config_ack == false);
  EXPECT(tlm.seq_echo == 7);
  EXPECT(tlm.enc[0] == 0x01020304);
}

static void test_unpack_rejects(void)
{
  uint8_t buf[URC_FRAME_LEN];
  urc_proto_tlm_t tlm;

  memset(buf, 0, sizeof(buf));
  buf[0] = 0x00;
  fill_crc(buf);
  EXPECT(urc_proto_unpack_tlm(buf, &tlm) == false);

  buf[0] = URC_SYNC_TLM;
  fill_crc(buf);
  buf[19] ^= 0xFF;
  EXPECT(urc_proto_unpack_tlm(buf, &tlm) == false);
}

static void test_config_ack(void)
{
  uint8_t buf[URC_FRAME_LEN];
  urc_proto_tlm_t tlm;

  memset(buf, 0, sizeof(buf));
  buf[0] = URC_SYNC_TLM;
  buf[1] = URC_STATUS_CONFIG_ACK;
  buf[2] = 9;
  buf[3] = URC_CMD_GET_VERSION;
  buf[4] = URC_RESULT_OK;
  buf[5] = 0; /* major */
  buf[6] = 1; /* minor */
  buf[7] = 0; /* patch */
  fill_crc(buf);

  EXPECT(urc_proto_unpack_tlm(buf, &tlm) == true);
  EXPECT(tlm.config_ack == true);
  EXPECT(tlm.cmd_echo == URC_CMD_GET_VERSION);
  EXPECT(tlm.result == URC_RESULT_OK);
  EXPECT(tlm.cfg_payload[0] == 0);
  EXPECT(tlm.cfg_payload[1] == 1);
  EXPECT(tlm.cfg_payload[2] == 0);
}

static void test_set_enable_frame(void)
{
  urc_proto_cmd_t cmd;
  uint8_t buf[URC_FRAME_LEN];

  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd = URC_CMD_SET_ENABLE;
  cmd.seq = 1;
  cmd.payload[0] = 1;
  urc_proto_pack_cmd(buf, &cmd);

  EXPECT(buf[1] == URC_CMD_SET_ENABLE);
  EXPECT(buf[11] == 1);
  EXPECT(buf[19] == urc_proto_crc8(buf, URC_FRAME_LEN - 1));
}

int main(void)
{
  test_crc_smbus();
  test_pack_cmd();
  test_unpack_encoders();
  test_unpack_rejects();
  test_config_ack();
  test_set_enable_frame();

  if (g_fails != 0) {
    fprintf(stderr, "%d failure(s)\n", g_fails);
    return 1;
  }
  puts("ok");
  return 0;
}
