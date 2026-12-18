#include "Connect/Msp.hpp"
#include "Connect/MspParser.hpp"
#include "Connect/MspProcessor.hpp"
#include "MockSerialStream.hpp"
#include "Telemetry/TelemetryCRSF.hpp"
#include "msp/msp_protocol.h"
#include "msp/msp_protocol_v2_betaflight.h"
#include "msp/msp_protocol_v2_common.h"
#include <Gps.hpp>
#include <Hal/Gpio.hpp>
#include <helper_3dmath.hpp>
#include <printf.h>
#include <cstring>
#include <unity.h>
#include <vector>

using namespace Espfc;
using namespace Espfc::Connect;

/*void setUp(void)
{
  ArduinoFakeReset();
}*/

// void tearDown(void) {
// // clean stuff up here
// }

#define MSP_V2_FLAG 0

void test_msp_v1_parse_header()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'M', '<'};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL(MSP_V1, msg.version);
}

void test_msp_v1_parse_no_payload()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'M', '<', 0, MSP_API_VERSION, 1};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_INT(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL_INT(MSP_API_VERSION, msg.cmd);
  TEST_ASSERT_EQUAL_UINT16(0, msg.received);
  TEST_ASSERT_EQUAL_INT(0, msg.remain());
  TEST_ASSERT_EQUAL_UINT8(1, msg.checksum);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_v1_parse_payload()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'M', '<', 2, MSP_API_VERSION, 1, 2, 0};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_INT(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL_INT(MSP_API_VERSION, msg.cmd);
  TEST_ASSERT_EQUAL_UINT16(2, msg.received);
  TEST_ASSERT_EQUAL_INT(2, msg.remain());
  TEST_ASSERT_EQUAL_UINT8(0, msg.checksum);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_v2_parse_header()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'X', '<'};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL(MSP_V2, msg.version);
}

void test_msp_v2_parse_no_payload()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'X', '<', MSP_V2_FLAG, MSP_API_VERSION, 0, 0, 0, 69};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_INT(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL_INT(MSP_API_VERSION, msg.cmd);
  TEST_ASSERT_EQUAL_UINT16(0, msg.received);
  TEST_ASSERT_EQUAL_INT(0, msg.remain());
  TEST_ASSERT_EQUAL_UINT8(69, msg.checksum2);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_v2_parse_payload()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t data[] = {'$', 'X', '<', MSP_V2_FLAG, MSP_API_VERSION, 0, 2, 0, 1, 2, 102};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_INT(MSP_TYPE_CMD, msg.dir);
  TEST_ASSERT_EQUAL_INT(MSP_API_VERSION, msg.cmd);
  TEST_ASSERT_EQUAL_UINT16(2, msg.received);
  TEST_ASSERT_EQUAL_INT(2, msg.remain());
  TEST_ASSERT_EQUAL_UINT8(102, msg.checksum2);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_v1_parse_checksum_high_bit()
{
  MspMessage msg;
  MspParser parser;
  const uint8_t cmd = 0xB5;
  const uint8_t crc = 0 ^ cmd;
  TEST_ASSERT_TRUE(crc >= 0x80);
  const uint8_t data[] = {'$', 'M', '<', 0, cmd, crc};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_UINT8(crc, msg.checksum);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_v2_parse_checksum_high_bit()
{
  MspMessage msg;
  MspParser parser;
  uint8_t data[] = {'$', 'X', '<', MSP_V2_FLAG, 0xB5, 0x00, 0, 0, 0};
  const uint8_t crc = Utils::crc8_dvb_s2(0, &data[3], 5);
  TEST_ASSERT_TRUE(crc >= 0x80);
  data[8] = crc;
  for (size_t i = 0; i < sizeof(data); i++)
  {
    parser.parse(data[i], msg);
  }
  TEST_ASSERT_EQUAL_UINT8(crc, msg.checksum2);
  TEST_ASSERT_EQUAL_UINT8(MSP_STATE_RECEIVED, msg.state);
}

void test_msp_message_append_bounds()
{
  MspMessage msg;
  uint8_t data[MSP_BUF_SIZE + 64];
  for (size_t i = 0; i < sizeof(data); i++)
  {
    data[i] = i;
  }
  msg.append(data, sizeof(data));
  TEST_ASSERT_EQUAL_UINT16(MSP_BUF_SIZE, msg.received);

  msg.append(data, 10);
  TEST_ASSERT_EQUAL_UINT16(MSP_BUF_SIZE, msg.received);
}

void test_msp_message_read_bounds()
{
  MspMessage msg;
  const uint8_t data[] = {1, 2};
  msg.append(data, sizeof(data));

  TEST_ASSERT_EQUAL_UINT8(1, msg.readU8());
  TEST_ASSERT_EQUAL_UINT8(2, msg.readU8());
  TEST_ASSERT_EQUAL_UINT8(0, msg.readU8());
  TEST_ASSERT_EQUAL_UINT32(0, msg.readU32());
  TEST_ASSERT_EQUAL_INT(0, msg.remain());

  msg.advance(255);
  TEST_ASSERT_EQUAL_INT(0, msg.remain());
  TEST_ASSERT_EQUAL_UINT16(2, msg.read);
}

void test_msp_response_write_bounds()
{
  MspResponse resp;
  for (size_t i = 0; i < MSP_BUF_OUT_SIZE + 64; i++)
  {
    resp.writeU8(i);
  }
  TEST_ASSERT_EQUAL_UINT16(MSP_BUF_OUT_SIZE, resp.len);
  TEST_ASSERT_EQUAL_INT(0, resp.remain());

  resp.advance(100);
  TEST_ASSERT_EQUAL_UINT16(MSP_BUF_OUT_SIZE, resp.len);
}

void test_msp_message_is_idle()
{
  MspMessage msg;
  TEST_ASSERT_TRUE(msg.isIdle());

  msg.state = MSP_STATE_HEADER_START;
  TEST_ASSERT_FALSE(msg.isIdle());

  msg.state = MSP_STATE_RECEIVED;
  TEST_ASSERT_FALSE(msg.isIdle());
}

void test_msp_response_write_u16_u32()
{
  MspResponse resp;
  resp.writeU16(0x1234);
  resp.writeU32(0xA1B2C3D4);
  TEST_ASSERT_EQUAL_UINT16(6, resp.len);
  const uint8_t expected[] = {0x34, 0x12, 0xD4, 0xC3, 0xB2, 0xA1};
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, resp.data, sizeof(expected));
}

void test_msp_response_write_data()
{
  MspResponse resp;
  resp.writeData("abcd", 3);
  TEST_ASSERT_EQUAL_UINT16(3, resp.len);
  TEST_ASSERT_EQUAL_UINT8_ARRAY("abc", resp.data, 3);

  resp.writeData("x", 0);
  resp.writeData("x", -1);
  TEST_ASSERT_EQUAL_UINT16(3, resp.len);
}

void test_msp_response_write_string()
{
  MspResponse resp;
  resp.writeString("hello");
  TEST_ASSERT_EQUAL_UINT16(5, resp.len);
  TEST_ASSERT_EQUAL_UINT8_ARRAY("hello", resp.data, 5);

  MspResponse empty;
  empty.writeString("");
  TEST_ASSERT_EQUAL_UINT16(0, empty.len);

  MspResponse longResp;
  char longStr[301];
  memset(longStr, 'z', 300);
  longStr[300] = '\0';
  longResp.writeString(longStr);
  TEST_ASSERT_EQUAL_UINT16(168, longResp.len);
}

void test_msp_response_write_pstring()
{
  MspResponse resp;
  resp.writePString("hello");
  TEST_ASSERT_EQUAL_UINT16(6, resp.len);
  TEST_ASSERT_EQUAL_UINT8(5, resp.data[0]);
  TEST_ASSERT_EQUAL_UINT8_ARRAY("hello", resp.data + 1, 5);

  MspResponse empty;
  empty.writePString("");
  TEST_ASSERT_EQUAL_UINT16(1, empty.len);
  TEST_ASSERT_EQUAL_UINT8(0, empty.data[0]);

  MspResponse longResp;
  char longStr[301];
  memset(longStr, 'z', 300);
  longStr[300] = '\0';
  longResp.writePString(longStr);
  TEST_ASSERT_EQUAL_UINT16(169, longResp.len);
  TEST_ASSERT_EQUAL_UINT8(168, longResp.data[0]);
}

static int processMsp(Model& model, uint16_t cmd, const std::vector<uint8_t>& payload)
{
  MspProcessor msp(model);
  MspMessage m;
  m.cmd = cmd;
  m.append(payload.data(), payload.size());
  MspResponse r;
  MockSerialStream serial;
  msp.processCommand(m, r, serial);
  return r.result;
}

void test_msp_set_cf_serial_config_known_port()
{
  Model model;
  const uint8_t baud = SERIAL_SPEED_INDEX_115200;
  processMsp(model, MSP_SET_CF_SERIAL_CONFIG, {SERIAL_ID_UART_1, SERIAL_FUNCTION_GPS, 0, baud, 0, 0, baud});

  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS, model.config.serial[SERIAL_UART_0].functionMask);
  TEST_ASSERT_EQUAL_INT(SERIAL_SPEED_115200, model.config.serial[SERIAL_UART_0].baud);
  TEST_ASSERT_EQUAL_INT(SERIAL_SPEED_115200, model.config.serial[SERIAL_UART_0].blackboxBaud);
}

void test_msp_set_cf_serial_config_unknown_port_is_skipped()
{
  Model model;
  const auto before = model.config.serial[SERIAL_UART_0];
  const uint8_t baud = SERIAL_SPEED_INDEX_115200;
  const std::vector<uint8_t> unknown = {SERIAL_ID_UART_2, SERIAL_FUNCTION_GPS, 0, baud, 0, 0, baud};
  const std::vector<uint8_t> known = {SERIAL_ID_UART_1, SERIAL_FUNCTION_GPS, 0, baud, 0, 0, baud};
  std::vector<uint8_t> payload = unknown;
  payload.insert(payload.end(), known.begin(), known.end());
  processMsp(model, MSP_SET_CF_SERIAL_CONFIG, payload);

  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS, model.config.serial[SERIAL_UART_0].functionMask);
  TEST_ASSERT_NOT_EQUAL_UINT32(before.functionMask, model.config.serial[SERIAL_UART_0].functionMask);
}

void test_msp_set_cf_serial_config_invalid_size()
{
  Model model;
  const auto before = model.config.serial[SERIAL_UART_0];
  const int result = processMsp(model, MSP_SET_CF_SERIAL_CONFIG, {SERIAL_ID_UART_1, SERIAL_FUNCTION_GPS, 0});

  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT32(before.functionMask, model.config.serial[SERIAL_UART_0].functionMask);
}

void test_msp2_set_serial_config_known_and_unknown_port()
{
  Model model;
  const uint8_t baud = SERIAL_SPEED_INDEX_115200;
  processMsp(model, MSP2_COMMON_SET_SERIAL_CONFIG,
             {2, SERIAL_ID_UART_2, SERIAL_FUNCTION_GPS, 0, 0, 0, baud, 0, 0, baud, SERIAL_ID_UART_1,
              SERIAL_FUNCTION_GPS, 0, 0, 0, baud, 0, 0, baud});

  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS, model.config.serial[SERIAL_UART_0].functionMask);
  TEST_ASSERT_EQUAL_INT(SERIAL_SPEED_115200, model.config.serial[SERIAL_UART_0].baud);
}

void test_msp2_set_serial_config_invalid_size()
{
  Model model;
  const int result = processMsp(model, MSP2_COMMON_SET_SERIAL_CONFIG, {1, SERIAL_ID_UART_1, 0});
  TEST_ASSERT_EQUAL_INT(-1, result);
}

void test_msp_serial_soft_1_default_config()
{
  Model model;
  TEST_ASSERT_EQUAL_INT(SERIAL_SOFT_1, model.getSerialIndexById(SERIAL_ID_SOFTSERIAL_2));
  TEST_ASSERT_EQUAL_INT(SERIAL_ID_SOFTSERIAL_2, model.config.serial[SERIAL_SOFT_1].id);
  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP, model.config.serial[SERIAL_SOFT_1].functionMask);
}

void test_msp_set_cf_serial_config_soft_1()
{
  Model model;
  const uint8_t baud = SERIAL_SPEED_INDEX_115200;
  processMsp(model, MSP_SET_CF_SERIAL_CONFIG, {SERIAL_ID_SOFTSERIAL_2, SERIAL_FUNCTION_NONE, 0, baud, 0, 0, 0});

  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_NONE, model.config.serial[SERIAL_SOFT_1].functionMask);
  TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP, model.config.serial[SERIAL_SOFT_0].functionMask);
}

static std::vector<uint8_t> cfSerialConfigIds(Model& model)
{
  MspProcessor msp(model);
  MspMessage m;
  m.cmd = MSP_CF_SERIAL_CONFIG;
  MspResponse r;
  MockSerialStream serial;
  msp.processCommand(m, r, serial);
  std::vector<uint8_t> ids;
  for (int i = 0; i + 7 <= r.len; i += 7)
  {
    ids.push_back(r.data[i]);
  }
  return ids;
}

void test_msp_cf_serial_config_reports_soft_serial_when_enabled()
{
  Model model;
  model.config.featureMask |= FEATURE_SOFTSERIAL;
  const std::vector<uint8_t> ids = cfSerialConfigIds(model);

  TEST_ASSERT_EQUAL_size_t(SERIAL_UART_COUNT, ids.size());
  TEST_ASSERT_EQUAL_UINT8(SERIAL_ID_SOFTSERIAL_1, ids[SERIAL_SOFT_0]);
  TEST_ASSERT_EQUAL_UINT8(SERIAL_ID_SOFTSERIAL_2, ids[SERIAL_SOFT_1]);
}

void test_msp_build_info_reports_capabilities()
{
  Model model;
  MspProcessor msp(model);
  MspMessage m;
  m.cmd = MSP_BUILD_INFO;
  MspResponse r;
  MockSerialStream serial;

  msp.processCommand(m, r, serial);

  TEST_ASSERT_EQUAL_INT(1, r.result);
  TEST_ASSERT_GREATER_THAN_UINT16(0, r.len);
}

void test_msp_cf_serial_config_hides_soft_serial_when_disabled()
{
  Model model;
  model.config.featureMask &= ~FEATURE_SOFTSERIAL;
  const std::vector<uint8_t> ids = cfSerialConfigIds(model);

  TEST_ASSERT_EQUAL_size_t(SERIAL_UART_COUNT - 2, ids.size());
  for (uint8_t id : ids)
  {
    TEST_ASSERT_TRUE(id < SERIAL_ID_SOFTSERIAL_1);
  }
}

void test_msp_set_rx_map_accepts_full_payload()
{
  Model model;
  const int result = processMsp(model, MSP_SET_RX_MAP, {3, 0, 1, 2, 7, 6, 5, 4});
  TEST_ASSERT_EQUAL_INT(1, result);
  TEST_ASSERT_EQUAL_UINT8(3, model.config.input.channel[0].map);
  TEST_ASSERT_EQUAL_UINT8(0, model.config.input.channel[1].map);
}

void test_msp_set_rx_map_rejects_short_payload()
{
  Model model;
  const auto before = model.config.input.channel[0].map;
  const int result = processMsp(model, MSP_SET_RX_MAP, {3, 0, 1, 2});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT8(before, model.config.input.channel[0].map);
}

void test_msp_set_pid_rejects_short_payload()
{
  Model model;
  const auto before = model.config.pid[FC_PID_ROLL].P;
  const int result = processMsp(model, MSP_SET_PID, {50, 50, 30});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT8(before, model.config.pid[FC_PID_ROLL].P);
}

void test_msp_set_mode_range_rejects_short_payload()
{
  Model model;
  const auto before = model.config.conditions[0];
  const int result = processMsp(model, MSP_SET_MODE_RANGE, {0, MODE_ARMED});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT8(before.id, model.config.conditions[0].id);
}

void test_msp_set_motor_accepts_partial_payload()
{
  Model model;
  model.state.output.disarmed[2] = 1000;
  const int result = processMsp(model, MSP_SET_MOTOR, {0x4c, 0x04, 0xb0, 0x04}); // 1100, 1200
  TEST_ASSERT_EQUAL_INT(1, result);
  TEST_ASSERT_EQUAL_INT16(1100, model.state.output.disarmed[0]);
  TEST_ASSERT_EQUAL_INT16(1200, model.state.output.disarmed[1]);
  TEST_ASSERT_EQUAL_INT16(1000, model.state.output.disarmed[2]);
}

void test_msp_set_motor_rejects_empty_payload()
{
  Model model;
  model.state.output.disarmed[0] = 1000;
  const int result = processMsp(model, MSP_SET_MOTOR, {0x4c});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_INT16(1000, model.state.output.disarmed[0]);
}

void test_msp_set_arming_config_accepts_legacy_payload()
{
  Model model;
  const int result = processMsp(model, MSP_SET_ARMING_CONFIG, {5, 0, 30});
  TEST_ASSERT_EQUAL_INT(1, result);
  TEST_ASSERT_EQUAL_UINT8(30, model.config.arming.smallAngle);
}

void test_msp_set_rc_deadband_rejects_short_payload()
{
  Model model;
  model.config.input.deadband = 3;
  const int result = processMsp(model, MSP_SET_RC_DEADBAND, {10, 0, 0, 0});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT8(3, model.config.input.deadband);
}

void test_msp_set_rx_config_rejects_short_payload()
{
  Model model;
  const auto before = model.config.input.maxCheck;
  const int result = processMsp(model, MSP_SET_RX_CONFIG, {0, 0xd0, 0x07, 0xdc, 0x05});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_INT16(before, model.config.input.maxCheck);
}

void test_msp_set_battery_config_payload_size()
{
  Model model;
  model.config.ibat.source = IBAT_SOURCE_ADC;
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP_SET_BATTERY_CONFIG, {34, 42, 35, 0, 0, 1}));
  TEST_ASSERT_EQUAL_INT(IBAT_SOURCE_ADC, model.config.ibat.source);
  TEST_ASSERT_EQUAL_INT(1, processMsp(model, MSP_SET_BATTERY_CONFIG, {34, 42, 35, 0, 0, 1, 0}));
  TEST_ASSERT_EQUAL_INT(IBAT_SOURCE_NONE, model.config.ibat.source);
}

void test_msp_set_rx_config_accepts_mandatory_prefix()
{
  Model model;
  // provider, maxcheck 1800, midrc 1500, mincheck 1100, spektrum bind, min 885, max 2115
  const int result =
      processMsp(model, MSP_SET_RX_CONFIG, {2, 0x08, 0x07, 0xdc, 0x05, 0x4c, 0x04, 0, 0x75, 0x03, 0x43, 0x08});
  TEST_ASSERT_EQUAL_INT(1, result);
  TEST_ASSERT_EQUAL_INT16(1800, model.config.input.maxCheck);
  TEST_ASSERT_EQUAL_INT16(1100, model.config.input.minCheck);
}

void test_msp_set_servo_configuration_payload_size()
{
  Model model;
  const auto before = model.config.output.channel[0].min;
  const std::vector<uint8_t> full = {0, 0x40, 0x06, 0x4c, 0x04, 0xdc, 0x05, 100, 0xff, 0, 0, 0, 0};
  const std::vector<uint8_t> shortPayload(full.begin(), full.end() - 1);
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP_SET_SERVO_CONFIGURATION, shortPayload));
  TEST_ASSERT_EQUAL_INT16(before, model.config.output.channel[0].min);
  TEST_ASSERT_EQUAL_INT(1, processMsp(model, MSP_SET_SERVO_CONFIGURATION, full));
  TEST_ASSERT_EQUAL_INT16(1600, model.config.output.channel[0].min);
  TEST_ASSERT_EQUAL_INT16(1100, model.config.output.channel[0].max);
  TEST_ASSERT_EQUAL_INT16(1500, model.config.output.channel[0].neutral);
}

void test_msp_set_vtx_config_rejects_short_payload()
{
  Model model;
  const auto before = model.config.vtx.band;
  const int result = processMsp(model, MSP_SET_VTX_CONFIG, {1});
  TEST_ASSERT_EQUAL_INT(-1, result);
  TEST_ASSERT_EQUAL_UINT8(before, model.config.vtx.band);
}

struct MspMinSize
{
  uint16_t cmd;
  size_t size;
};

static const MspMinSize MSP_MIN_SIZES[] = {
    {MSP_SET_FEATURE_CONFIG, 4},
    {MSP_SET_VOLTAGE_METER_CONFIG, 4},
    {MSP_SET_CURRENT_METER_CONFIG, 5},
    {MSP_SET_ACC_TRIM, 4},
    {MSP_SET_MIXER_CONFIG, 2},
    {MSP_SET_SENSOR_CONFIG, 3},
    {MSP_SET_SENSOR_ALIGNMENT, 3},
    {MSP_SET_BEEPER_CONFIG, 4},
    {MSP_SET_BOARD_ALIGNMENT_CONFIG, 6},
    {MSP_SET_RSSI_CONFIG, 1},
    {MSP_SET_MOTOR_CONFIG, 6},
    {MSP_SET_FAILSAFE_CONFIG, 8},
    {MSP_SET_RXFAIL_CONFIG, 4},
    {MSP_SET_ADVANCED_CONFIG, 6},
    {MSP_SET_COMPASS_CONFIG, 2},
    {MSP_SET_FILTER_CONFIG, 5},
    {MSP_SET_PID_ADVANCED, 17},
    {MSP_SET_SIMPLIFIED_TUNING, 53},
    {MSP_CALCULATE_SIMPLIFIED_PID, 17},
    {MSP_CALCULATE_SIMPLIFIED_GYRO, 18},
    {MSP_CALCULATE_SIMPLIFIED_DTERM, 18},
    {MSP_SET_ARMING_DISABLED, 1},
    {MSP_SET_GPS_CONFIG, 4},
};

void test_msp_set_commands_reject_payload_shorter_than_minimum()
{
  for (const auto& c : MSP_MIN_SIZES)
  {
    Model model;
    const std::vector<uint8_t> payload(c.size - 1, 0);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, processMsp(model, c.cmd, payload), "short payload accepted");
  }
}

void test_msp_set_commands_accept_minimum_payload()
{
  for (const auto& c : MSP_MIN_SIZES)
  {
    Model model;
    const std::vector<uint8_t> payload(c.size, 0);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, processMsp(model, c.cmd, payload), "minimum payload rejected");
  }
}

void test_msp_set_blackbox_config_full_payload()
{
  Model model;
  TEST_ASSERT_EQUAL_INT(1, processMsp(model, MSP_SET_BLACKBOX_CONFIG, {3, 1, 1, 0, 0, 2}));
  TEST_ASSERT_EQUAL_UINT8(3, model.config.blackbox.dev);
  TEST_ASSERT_EQUAL_UINT8(2, model.config.blackbox.pDenom);
}

void test_msp_set_blackbox_config_short_payload()
{
  Model model;
  const auto before = model.config.blackbox.dev;
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP_SET_BLACKBOX_CONFIG, {3, 1}));
  TEST_ASSERT_EQUAL_UINT8(before, model.config.blackbox.dev);
}

void test_msp_set_blackbox_config_zero_rate_denom_rejected()
{
  Model model;
  const auto before = model.config.blackbox.dev;
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP_SET_BLACKBOX_CONFIG, {3, 1, 0}));
  TEST_ASSERT_EQUAL_UINT8(before, model.config.blackbox.dev);
}

void test_msp_set_blackbox_config_zero_p_ratio_rejected()
{
  Model model;
  const auto before = model.config.blackbox.dev;
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP_SET_BLACKBOX_CONFIG, {3, 1, 1, 0, 0}));
  TEST_ASSERT_EQUAL_UINT8(before, model.config.blackbox.dev);
}

void test_msp2_set_text_craft_name()
{
  Model model;
  TEST_ASSERT_EQUAL_INT(1, processMsp(model, MSP2_SET_TEXT, {MSP2TEXT_CRAFT_NAME, 3, 'a', 'b', 'c'}));
  TEST_ASSERT_EQUAL_STRING("abc", model.config.modelName);
}

void test_msp2_set_text_rejects_short_payload()
{
  Model model;
  model.config.modelName[0] = 'x';
  model.config.modelName[1] = 0;
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP2_SET_TEXT, {MSP2TEXT_CRAFT_NAME}));
  TEST_ASSERT_EQUAL_INT(-1, processMsp(model, MSP2_SET_TEXT, {MSP2TEXT_CRAFT_NAME, 3, 'a'}));
  TEST_ASSERT_EQUAL_STRING("x", model.config.modelName);
}

void test_telemetry_crsf_send_msp_oversized_response()
{
  Model model;
  Telemetry::TelemetryCRSF tlm(model);
  MspResponse resp;
  resp.version = MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  for (size_t i = 0; i < 236; i++) // serialized 242 bytes, 238 bytes to send, more than 4 * 57 chunks
  {
    resp.writeU8(i & 0xff);
  }
  MockSerialStream serial;
  const int iters = tlm.sendMsp(serial, resp, Rc::CRSF_ADDRESS_RADIO_TRANSMITTER);

  TEST_ASSERT_EQUAL_INT(5, iters);                         // ceil(238 / 57)
  TEST_ASSERT_EQUAL_size_t(4 * 64 + 17, serial.data.size()); // 4 full frames + last frame (15 + addr + len)
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_msp_set_cf_serial_config_known_port);
  RUN_TEST(test_msp_set_cf_serial_config_unknown_port_is_skipped);
  RUN_TEST(test_msp_set_cf_serial_config_invalid_size);
  RUN_TEST(test_msp2_set_serial_config_known_and_unknown_port);
  RUN_TEST(test_msp2_set_serial_config_invalid_size);
  RUN_TEST(test_msp_serial_soft_1_default_config);
  RUN_TEST(test_msp_set_cf_serial_config_soft_1);
  RUN_TEST(test_msp_cf_serial_config_reports_soft_serial_when_enabled);
  RUN_TEST(test_msp_build_info_reports_capabilities);
  RUN_TEST(test_msp_cf_serial_config_hides_soft_serial_when_disabled);
  RUN_TEST(test_msp_set_rx_map_accepts_full_payload);
  RUN_TEST(test_msp_set_rx_map_rejects_short_payload);
  RUN_TEST(test_msp_set_pid_rejects_short_payload);
  RUN_TEST(test_msp_set_mode_range_rejects_short_payload);
  RUN_TEST(test_msp_set_motor_accepts_partial_payload);
  RUN_TEST(test_msp_set_motor_rejects_empty_payload);
  RUN_TEST(test_msp_set_arming_config_accepts_legacy_payload);
  RUN_TEST(test_msp_set_rc_deadband_rejects_short_payload);
  RUN_TEST(test_msp_set_rx_config_rejects_short_payload);
  RUN_TEST(test_msp_set_battery_config_payload_size);
  RUN_TEST(test_msp_set_rx_config_accepts_mandatory_prefix);
  RUN_TEST(test_msp_set_servo_configuration_payload_size);
  RUN_TEST(test_msp_set_vtx_config_rejects_short_payload);
  RUN_TEST(test_msp_set_commands_reject_payload_shorter_than_minimum);
  RUN_TEST(test_msp_set_commands_accept_minimum_payload);
  RUN_TEST(test_msp_set_blackbox_config_full_payload);
  RUN_TEST(test_msp_set_blackbox_config_short_payload);
  RUN_TEST(test_msp_set_blackbox_config_zero_rate_denom_rejected);
  RUN_TEST(test_msp_set_blackbox_config_zero_p_ratio_rejected);
  RUN_TEST(test_msp2_set_text_craft_name);
  RUN_TEST(test_msp2_set_text_rejects_short_payload);
  RUN_TEST(test_telemetry_crsf_send_msp_oversized_response);
  RUN_TEST(test_msp_message_append_bounds);
  RUN_TEST(test_msp_message_read_bounds);
  RUN_TEST(test_msp_response_write_bounds);
  RUN_TEST(test_msp_message_is_idle);
  RUN_TEST(test_msp_response_write_u16_u32);
  RUN_TEST(test_msp_response_write_data);
  RUN_TEST(test_msp_response_write_string);
  RUN_TEST(test_msp_response_write_pstring);
  RUN_TEST(test_msp_v1_parse_header);
  RUN_TEST(test_msp_v1_parse_no_payload);
  RUN_TEST(test_msp_v1_parse_payload);
  RUN_TEST(test_msp_v2_parse_header);
  RUN_TEST(test_msp_v2_parse_no_payload);
  RUN_TEST(test_msp_v2_parse_payload);
  RUN_TEST(test_msp_v1_parse_checksum_high_bit);
  RUN_TEST(test_msp_v2_parse_checksum_high_bit);

  return UNITY_END();
}