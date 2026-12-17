#include "Device/Input/InputCRSF.hpp"
#include "Device/Input/InputIBUS.hpp"
#include "Device/Input/InputSBUS.hpp"
#include "Input.hpp"
#include "MockSerialStream.hpp"
#include "TelemetryManager.hpp"
#include "msp/msp_protocol.h"
#include <ArduinoFake.h>
#include <Gps.hpp>
#include <platform.h>
#include <unity.h>

using namespace Espfc;
using namespace Espfc::Device::Input;
using namespace Espfc::Rc;
using namespace fakeit;

void test_input_crsf_rc_valid()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0xDF, 0xD9, 0xC0, 0xF7, 0x8B, 0x5F, 0x94, 0xAF,
                          0x7C, 0xE5, 0x2B, 0x5F, 0xF9, 0xCA, 0x07, 0x00, 0x00, 0x4C, 0x7C, 0xE2, 0x23};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_UINT8(data[i], frame_data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x23, crc);
  TEST_ASSERT_EQUAL_UINT8(0x23, frame.crc());

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);

  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(1));
  TEST_ASSERT_EQUAL_UINT16(1425u, input.get(2));
  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(3));
  TEST_ASSERT_EQUAL_UINT16(1000u, input.get(4));
  TEST_ASSERT_EQUAL_UINT16(1000u, input.get(5));
}

void test_input_crsf_rc_valid_no_payload()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x02, 0x16, 0xD3};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_UINT8(data[i], frame_data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0xD3, crc);
  TEST_ASSERT_EQUAL_UINT8(0xD3, frame.crc());

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x02, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);
}

void test_input_crsf_rc_prefix()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  // prefix with few random bytes
  const uint8_t data[] = {0xA1, 0x04, 0xC5, 0x09, 0xC8, 0x18, 0x16, 0xE0, 0x03, 0xDF, 0xD9, 0xC0, 0xF7, 0x8B, 0x5F,
                          0x94, 0xAF, 0x7C, 0xE5, 0x2B, 0x5F, 0xF9, 0xCA, 0x07, 0x00, 0x00, 0x4C, 0x7C, 0xE2, 0x23};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x23, crc);

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);

  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(1));
}

void test_crsf_encode_rc()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  const uint8_t expected[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0x2B, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F,
                              0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xDB};

  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  TEST_ASSERT_EQUAL_UINT8(expected[0], frame_data[0]); // addr
  TEST_ASSERT_EQUAL_UINT8(expected[1], frame_data[1]); // size
  TEST_ASSERT_EQUAL_UINT8(expected[2], frame_data[2]); // type
  TEST_ASSERT_EQUAL_UINT8(expected[3], frame_data[3]);
  TEST_ASSERT_EQUAL_UINT8(expected[4], frame_data[4]);
  TEST_ASSERT_EQUAL_UINT8(expected[5], frame_data[5]);
  TEST_ASSERT_EQUAL_UINT8(expected[6], frame_data[6]);
  TEST_ASSERT_EQUAL_UINT8(expected[7], frame_data[7]);
  TEST_ASSERT_EQUAL_UINT8(expected[8], frame_data[8]);
  TEST_ASSERT_EQUAL_UINT8(expected[9], frame_data[9]);
  TEST_ASSERT_EQUAL_UINT8(expected[10], frame_data[10]);
  TEST_ASSERT_EQUAL_UINT8(expected[11], frame_data[11]);
  TEST_ASSERT_EQUAL_UINT8(expected[12], frame_data[12]);
  TEST_ASSERT_EQUAL_UINT8(expected[13], frame_data[13]);
  TEST_ASSERT_EQUAL_UINT8(expected[14], frame_data[14]);
  TEST_ASSERT_EQUAL_UINT8(expected[15], frame_data[15]);
  TEST_ASSERT_EQUAL_UINT8(expected[16], frame_data[16]);
  TEST_ASSERT_EQUAL_UINT8(expected[17], frame_data[17]);
  TEST_ASSERT_EQUAL_UINT8(expected[18], frame_data[18]);
  TEST_ASSERT_EQUAL_UINT8(expected[19], frame_data[19]);
  TEST_ASSERT_EQUAL_UINT8(expected[20], frame_data[20]);
  TEST_ASSERT_EQUAL_UINT8(expected[21], frame_data[21]);
  TEST_ASSERT_EQUAL_UINT8(expected[22], frame_data[22]);
  TEST_ASSERT_EQUAL_UINT8(expected[23], frame_data[23]);
  TEST_ASSERT_EQUAL_UINT8(expected[24], frame_data[24]);
  TEST_ASSERT_EQUAL_UINT8(expected[25], frame_data[25]); // crc

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0xdb, crc);

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);
}

void test_crsf_decode_rc_struct()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  Crsf::decodeRcData(channels, (const CrsfData*)frame.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(988, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}

void test_crsf_decode_rc_shift8()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  Crsf::decodeRcDataShift8(channels, (const CrsfData*)frame.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(988, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}

/*void test_crsf_decode_rc_shift32()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 191;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = { 0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0};

  Crsf::decodeRcDataShift32(channels, (const CrsfData*)frame.message.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(1000, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}*/

void test_crsf_encode_tlm()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  frame.prepare(CRSF_FRAMETYPE_HEARTBEAT);
  frame.writeU8(0x01);
  frame.finalize();

  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.addr);       // addr
  TEST_ASSERT_EQUAL_UINT8(0x03, frame.size);       // size
  TEST_ASSERT_EQUAL_UINT8(0x0B, frame.type);       // type: heartbeat
  TEST_ASSERT_EQUAL_UINT8(0x01, frame.payload[0]); // payload
  TEST_ASSERT_EQUAL_UINT8(0x90, frame.payload[1]); // crc

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x90, crc);
}

void test_crsf_message_write_u16_u32_string()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  frame.prepare(CRSF_FRAMETYPE_DEVICE_INFO);
  frame.writeU16(0x1234);
  frame.writeU32(0xA1B2C3D4);
  frame.writeString("ab");
  frame.writeString("cd", true);

  const uint8_t expected[] = {0x34, 0x12, 0xD4, 0xC3, 0xB2, 0xA1, 'a', 'b', 'c', 'd', 0};
  TEST_ASSERT_EQUAL_UINT8(sizeof(expected) + 2, frame.size);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, frame.payload, sizeof(expected));
}

void test_crsf_encode_msp_v1()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  resp.writeU8(1);
  resp.writeU8(2);
  resp.writeU8(3);

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, true, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(10, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x30, frame.payload[2]); // status

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]); // type // api_version(1)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[5]); // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[6]); // param2
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[7]); // param3

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x6D, frame.crc());
}

void test_crsf_encode_msp_v1_fragmented()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  for (size_t i = 0; i < 64; i++)
  {
    resp.writeU8(i);
  }

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, true, beg, end);
  TEST_ASSERT_FALSE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(62, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x30, frame.payload[2]); // status

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(64, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]);  // type // api_version(1)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[5]); // param0
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[6]); // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[7]); // param2

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0xFE, frame.crc());

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, false, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(14, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x21, frame.payload[2]); // status

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(55, frame.payload[3]); // param55
  TEST_ASSERT_EQUAL_UINT8(56, frame.payload[4]); // param56
  TEST_ASSERT_EQUAL_UINT8(57, frame.payload[5]); // param57

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x73, frame.crc());
}

void test_crsf_encode_msp_v2()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V2;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  resp.writeU8(1);
  resp.writeU8(2);
  resp.writeU8(3);

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0xff;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 2, seq, true, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(13, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter addr
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC addr
  TEST_ASSERT_EQUAL_UINT8(0x5F, frame.payload[2]); // status flags

  // ext msp v2 header
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[3]); // flags
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]); // type: api_version(1) (lo)
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[5]); // type: api_version(1) (hi)
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[6]); // size (lo)
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[7]); // size (hi)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[8]);  // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[9]);  // param2
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[10]); // param3

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x10, frame.crc());
}

void test_crsf_decode_msp_v1()
{
  const uint8_t data[] = {0xc8, 0x08, 0x7a, 0xc8, 0xea, 0x32, 0x00, 0x70, 0x70, 0x4b};
  CrsfMessage frame;
  std::copy_n(data, sizeof(data), (uint8_t*)&frame);

  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame, m, origin);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x08, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_REQ, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[0]); // FC addr
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[1]); // radio-transmitter addr (origin)
  TEST_ASSERT_EQUAL_UINT8(0x32, frame.payload[2]); // status flags

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(0x00, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(0x70, frame.payload[4]); // type: msp_pid(0x70)

  // ext msp payload
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_UINT8(Connect::MSP_V1, m.version);
  TEST_ASSERT_EQUAL_UINT8(0, m.received);
  TEST_ASSERT_EQUAL_UINT8(0x70, m.cmd);

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x4B, frame.crc());

  // origin
  TEST_ASSERT_EQUAL_UINT8(0xEA, origin);
}

void test_csrf_decode_msp_v1_fragmented()
{
  // generate example msp message into buffer
  uint8_t buff[64] = {0};
  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  for (uint8_t i = 0; i < 32; i++)
  {
    resp.writeU8(i);
  }
  resp.serialize(buff, sizeof(buff));

  // we need only range from 3 to 37
  const size_t dataLen = 34;
  const uint8_t* dataPtr = buff + 3;                 // skip msp header ($M<)
  const uint8_t flags1 = (1 << 5) | (1 << 4) | 0x00; // v(1) + start(1) + sequence(0)
  const uint8_t flags2 = (1 << 5) | (0 << 4) | 0x01; // v(1) + start(0) + sequence(1)
  const uint8_t dst = CRSF_ADDRESS_FLIGHT_CONTROLLER;
  const uint8_t src = CRSF_ADDRESS_RADIO_TRANSMITTER;

  // create first fragmented frame
  CrsfMessage frame1;
  frame1.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame1.writeU8(dst);
  frame1.writeU8(src);
  frame1.writeU8(flags1);
  for (size_t i = 0; i < 17; i++)
  {
    frame1.writeU8(dataPtr[i]);
  }
  frame1.finalize();
  TEST_ASSERT_EQUAL_UINT8(22, frame1.size);

  // create second fragmented frame
  CrsfMessage frame2;
  frame2.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame2.writeU8(dst);
  frame2.writeU8(src);
  frame2.writeU8(flags2);
  for (size_t i = 17; i < dataLen; i++)
  {
    frame2.writeU8(dataPtr[i]);
  }
  frame2.finalize();
  TEST_ASSERT_EQUAL_UINT8(22, frame2.size);

  // decode first frame
  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame1, m, origin);

  TEST_ASSERT_FALSE(m.isReady()); // not ready until we get the rest of the data
  TEST_ASSERT_TRUE(m.isCmd());

  // decode second frame
  Crsf::decodeMsp(frame2, m, origin);

  // assert that we receied same message that is valid and complete
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isCmd());
  TEST_ASSERT_EQUAL_UINT8(Connect::MSP_V1, m.version);
  TEST_ASSERT_EQUAL_UINT8(MSP_API_VERSION, m.cmd);
  TEST_ASSERT_EQUAL_UINT8(32, m.received);
  TEST_ASSERT_EQUAL_UINT8(32, m.expected);

  for (uint8_t i = 0; i < 32; i++)
  {
    TEST_ASSERT_EQUAL_UINT8(i, m.buffer[i]);
  }

  TEST_ASSERT_EQUAL_UINT8(src, origin);
}

struct GuardedCrsfMessage
{
  CrsfMessage frame;
  uint8_t guard[4];
} __attribute__((__packed__));

static bool guardIntact(const GuardedCrsfMessage& m)
{
  for (size_t i = 0; i < sizeof(m.guard); i++)
  {
    if (m.guard[i] != 0xAA) return false;
  }
  return true;
}

void test_crsf_message_fits_max_frame()
{
  TEST_ASSERT_EQUAL(CRSF_FRAME_SIZE_MAX, sizeof(CrsfMessage));
  TEST_ASSERT_EQUAL(57, CRSF_MSP_CHUNK_SIZE_MAX);
}

void test_input_crsf_parse_max_frame()
{
  CrsfMessage src;
  src.prepare(CRSF_FRAMETYPE_MSP_REQ);
  src.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  src.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  src.writeU8((1 << 5) | (1 << 4));
  for (size_t i = 0; i < CRSF_MSP_CHUNK_SIZE_MAX; i++)
  {
    src.writeU8(i);
  }
  src.finalize();
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAME_SIZE_MAX - 2, src.size);

  InputCRSF input;
  GuardedCrsfMessage dst;
  memset(&dst, 0xAA, sizeof(dst));

  When(Method(ArduinoFake(), micros)).Return(0);
  input.begin(nullptr, nullptr);

  const uint8_t* data = reinterpret_cast<const uint8_t*>(&src);
  for (size_t i = 0; i < src.size + 2u; i++)
  {
    input.parse(dst.frame, data[i]);
  }

  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_UINT8(src.size, dst.frame.size);
  TEST_ASSERT_EQUAL_UINT8(src.crc(), dst.frame.crc());
  TEST_ASSERT_EQUAL_UINT8(src.crc(), dst.frame.payload[dst.frame.size - 2]);
}

void test_crsf_encode_msp_max_chunk()
{
  GuardedCrsfMessage dst;
  memset(&dst, 0xAA, sizeof(dst));

  uint8_t data[100];
  for (size_t i = 0; i < sizeof(data); i++)
  {
    data[i] = i;
  }
  const uint8_t* end = data + sizeof(data);

  const uint8_t* next = Crsf::encodeMspData(dst.frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, 0, true, data, end);

  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_PTR(data + CRSF_MSP_CHUNK_SIZE_MAX, next);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAME_SIZE_MAX - 2, dst.frame.size);
  TEST_ASSERT_EQUAL_UINT8(dst.frame.crc(), dst.frame.payload[dst.frame.size - 2]);

  // invalid range must not produce negative length
  next = Crsf::encodeMspData(dst.frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, 0, true, end, data);
  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_PTR(end, next);
  TEST_ASSERT_EQUAL_UINT8(5, dst.frame.size);
}

static CrsfMessage makeMspFrame(uint8_t status, const uint8_t* data, size_t len)
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  frame.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  frame.writeU8(status);
  frame.write(data, len);
  frame.finalize();
  return frame;
}

void test_crsf_decode_msp_too_short_frame()
{
  Connect::MspMessage m;
  uint8_t origin = 0;

  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  frame.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame.finalize();

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

void test_crsf_decode_msp_v1_truncated_header()
{
  // header claims 255 bytes, but frame has no room for msp header
  const uint8_t data[] = {0xff};
  CrsfMessage frame = makeMspFrame((1 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_v2_truncated_header()
{
  // v2 header: flags, cmd(lo, hi), size(lo, hi) = 0xffff, truncated
  const uint8_t data[] = {0x00, 0x70, 0x00};
  CrsfMessage frame = makeMspFrame((2 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_v2_size_too_large()
{
  const uint8_t data[] = {0x00, 0x70, 0x00, 0xff, 0xff, 1, 2, 3};
  CrsfMessage frame = makeMspFrame((2 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_continuation_too_short_frame()
{
  // v1 header: size=32, cmd=1, then first 10 bytes of payload
  uint8_t data[12] = {32, MSP_API_VERSION};
  CrsfMessage frame1 = makeMspFrame((1 << 5) | (1 << 4) | 0x00, data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame1, m, origin);
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(10, m.received);
  TEST_ASSERT_EQUAL_UINT16(32, m.expected);

  // continuation frame without room for status byte and data
  CrsfMessage frame2;
  memset(&frame2, 0, sizeof(frame2));
  frame2.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame2.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame2.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  frame2.finalize();
  frame2.payload[2] = (1 << 5) | 0x01; // status in place of crc, sequence matches

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame2, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

void test_crsf_decode_msp_continuation_after_complete()
{
  const uint8_t data[] = {0, MSP_API_VERSION};
  CrsfMessage frame1 = makeMspFrame((1 << 5) | (1 << 4) | 0x00, data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(1, Crsf::decodeMsp(frame1, m, origin));

  const uint8_t extra[] = {1, 2, 3};
  CrsfMessage frame2 = makeMspFrame((1 << 5) | 0x01, extra, sizeof(extra));

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame2, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

void test_input_crsf_rc_short_frame_ignored()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  When(Method(ArduinoFake(), micros)).Return(0);
  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x02, 0x16, 0xD3};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  TEST_ASSERT_EQUAL_UINT16(0, input.get(0));
}

void test_input_ibus_rc_valid()
{
  InputIBUS input;
  InputIBUS::IBusData frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr);

  // const uint8_t data[] = {
  //   0x20, 0x40,  // preambule (len, cmd)
  //   0xDC, 0x05,  0xDC, 0x05,  0xBE, 0x05,  0xDC, 0x05, // channel 1-4
  //   0xD0, 0x07,  0xD0, 0x07,  0xDC, 0x05,  0xDC, 0x05, // channel 5-8
  //   0xDC, 0x05,  0xDC, 0x05,  0xDC, 0x05,  0xDC, 0x05, // channel 9-12
  //   0xDC, 0x05,  0xDC, 0x05,  // channel 13-14
  //   0x83, 0xF3  // checksum
  // };

  const uint8_t data[] = {
      0x20, 0x40, 0xDB, 0x05, 0xDC, 0x05, 0x54, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xD0, 0x07, 0xD2, 0x05,
      0xE8, 0x03, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDA, 0xF3,
  };
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_HEX8(data[i], frame_data[i]);
  }

  TEST_ASSERT_EQUAL_HEX16(0xF3DA, frame.checksum);

  TEST_ASSERT_EQUAL_HEX8(0x20, frame.len);
  TEST_ASSERT_EQUAL_HEX8(0x40, frame.cmd);

  TEST_ASSERT_EQUAL_UINT16(1499, frame.ch[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[1]);
  TEST_ASSERT_EQUAL_UINT16(1364, frame.ch[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[3]);
  TEST_ASSERT_EQUAL_UINT16(1000, frame.ch[4]);
  TEST_ASSERT_EQUAL_UINT16(2000, frame.ch[5]);
  TEST_ASSERT_EQUAL_UINT16(1490, frame.ch[6]);
  TEST_ASSERT_EQUAL_UINT16(1000, frame.ch[7]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[11]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[13]);

  TEST_ASSERT_EQUAL_UINT16(1499, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(1));
  TEST_ASSERT_EQUAL_UINT16(1364, input.get(2));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(3));
  TEST_ASSERT_EQUAL_UINT16(1000, input.get(4));
  TEST_ASSERT_EQUAL_UINT16(2000, input.get(5));
  TEST_ASSERT_EQUAL_UINT16(1490, input.get(6));
  TEST_ASSERT_EQUAL_UINT16(1000, input.get(7));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(8));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(9));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(10));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(11));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(12));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(13));
}

void test_input_frame_rate_zero_delta()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(5000);
  Model model;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);
  model.state.input.frameTime = 5000;
  model.state.input.frameDelta = 0;

  input.updateFrameRate();

  TEST_ASSERT_EQUAL_UINT32(1, model.state.input.frameDelta);
  TEST_ASSERT_EQUAL_UINT32(1000000, model.state.input.frameRate);
}

static void pushSbusFrame(MockSerialStream& serial, uint16_t rawVal, uint8_t flags)
{
  SbusData frame;
  memset(&frame, 0, sizeof(frame));
  frame.syncByte = 0x0F;
  frame.chan0 = rawVal;
  frame.chan1 = rawVal;
  frame.chan2 = rawVal;
  frame.chan3 = rawVal;
  frame.chan4 = rawVal;
  frame.chan5 = rawVal;
  frame.chan6 = rawVal;
  frame.chan7 = rawVal;
  frame.chan8 = rawVal;
  frame.chan9 = rawVal;
  frame.chan10 = rawVal;
  frame.chan11 = rawVal;
  frame.chan12 = rawVal;
  frame.chan13 = rawVal;
  frame.chan14 = rawVal;
  frame.chan15 = rawVal;
  frame.flags = flags;
  frame.endByte = 0x00;

  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&frame);
  for (size_t i = 0; i < sizeof(frame); i++)
  {
    serial.rx.push_back(bytes[i]);
  }
}

static void setupSbusInput(Model& model, MockSerialStream& serial, Input& input)
{
  model.config.featureMask |= Espfc::FEATURE_RX_SERIAL;
  model.config.input.serialRxProvider = SERIALRX_SBUS;
  model.config.serial[SERIAL_UART_0].functionMask = SERIAL_FUNCTION_RX_SERIAL;
  model.state.serial[SERIAL_UART_0].stream = &serial;
  model.state.input.timer.rate = 500;
  model.state.loopTimer.rate = 500;
  input.begin();
}

void test_input_sbus_signal_loss_triggers_failsafe()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 4; // 400 ms stage 2 timeout
  setupSbusInput(model, serial, input);
  model.updateModes(1 << MODE_ARMED);

  // Send valid SBUS frames every 10 ms to settle frameCount >= 5 and signalTime
  uint32_t now = 0;
  for (int i = 0; i < 6; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, 0);
    input.update();
  }

  const uint32_t lastValidTime = now;
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Keep sending SBUS SIGNAL_LOSS frames every 10 ms up to 190 ms (before stage 1 at 200 ms)
  for (int i = 0; i < 19; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(190000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Next lost frame reaches 200 ms -> stage 1
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(200000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Continue lost frames past 400 ms stage 2 timeout (410 ms) -> stage 2 & disarm
  for (int i = 0; i < 21; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(410000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_LANDED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_TRUE(model.state.input.rxFailSafe);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_EQUAL(DISARM_REASON_FAILSAFE, model.state.mode.disarmReason);
}

void test_input_sbus_signal_loss_keeps_last_channels()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  setupSbusInput(model, serial, input);

  // Send 6 valid frames with rawVal=1312 -> convert(1312) = 1700 us
  uint32_t now = 0;
  for (int i = 0; i < 6; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 1312, 0);
    input.update();
  }

  const int16_t expectedRoll = 1700 - model.config.input.deadband;
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.raw[0]);
  TEST_ASSERT_EQUAL_INT16(expectedRoll, model.state.input.buffer[0]);
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.buffer[AXIS_THRUST]);

  // Send a SIGNAL_LOSS frame carrying different channel values (rawVal=192 -> 1000 us)
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 192, SBUS_FLAG_SIGNAL_LOSS);
  input.update();

  // Last valid channel values must be preserved
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.raw[0]);
  TEST_ASSERT_EQUAL_INT16(expectedRoll, model.state.input.buffer[0]);
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.buffer[AXIS_THRUST]);
}

void test_input_sbus_signal_loss_keeps_frame_rate_and_recovers()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 5; // 500 ms
  setupSbusInput(model, serial, input);

  // Converge frameDelta to 10000 us (100 Hz)
  uint32_t now = 0;
  for (int i = 0; i < 40; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, 0);
    input.update();
  }

  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);

  // Send 25 SIGNAL_LOSS frames at 10 ms intervals (250 ms -> enters stage 1)
  for (int i = 0; i < 25; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);

  // Recover with a valid frame 10 ms later
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 992, 0);
  input.update();

  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_EQUAL_UINT32(0, model.state.input.lossTime);
  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.signalTime);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_input_crsf_rc_valid);
  RUN_TEST(test_input_frame_rate_zero_delta);
  RUN_TEST(test_input_crsf_rc_valid_no_payload);
  RUN_TEST(test_input_crsf_rc_prefix);
  RUN_TEST(test_crsf_encode_rc);
  RUN_TEST(test_crsf_decode_rc_struct);
  RUN_TEST(test_crsf_decode_rc_shift8);
  // RUN_TEST(test_crsf_decode_rc_shift32);
  RUN_TEST(test_crsf_encode_tlm);
  RUN_TEST(test_crsf_message_write_u16_u32_string);
  RUN_TEST(test_crsf_encode_msp_v1);
  RUN_TEST(test_crsf_encode_msp_v1_fragmented);
  RUN_TEST(test_crsf_encode_msp_v2);
  RUN_TEST(test_crsf_decode_msp_v1);
  RUN_TEST(test_csrf_decode_msp_v1_fragmented);
  RUN_TEST(test_crsf_message_fits_max_frame);
  RUN_TEST(test_input_crsf_parse_max_frame);
  RUN_TEST(test_crsf_encode_msp_max_chunk);
  RUN_TEST(test_crsf_decode_msp_too_short_frame);
  RUN_TEST(test_crsf_decode_msp_v1_truncated_header);
  RUN_TEST(test_crsf_decode_msp_v2_truncated_header);
  RUN_TEST(test_crsf_decode_msp_v2_size_too_large);
  RUN_TEST(test_crsf_decode_msp_continuation_too_short_frame);
  RUN_TEST(test_crsf_decode_msp_continuation_after_complete);
  RUN_TEST(test_input_crsf_rc_short_frame_ignored);
  RUN_TEST(test_input_ibus_rc_valid);
  RUN_TEST(test_input_sbus_signal_loss_triggers_failsafe);
  RUN_TEST(test_input_sbus_signal_loss_keeps_last_channels);
  RUN_TEST(test_input_sbus_signal_loss_keeps_frame_rate_and_recovers);

  return UNITY_END();
}