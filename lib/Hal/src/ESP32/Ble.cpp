#if defined(ESP32)

#include <sdkconfig.h>

#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_BLUEDROID_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)

#include "Hal/Ble.hpp"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <esp_bt.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_gap_ble_api.h>
#include <esp_gatt_common_api.h>
#include <esp_gatts_api.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>

namespace {

// GATT profile selection, both are recognized by Betaflight App (web, Tauri and Android).
// - ESPFC_BLE_PROFILE_NUS (default): Nordic UART Service, shown as "Nordic NRF" in Betaflight App,
//   also works with generic NUS terminals (nRF Toolbox, Serial Bluetooth Terminal).
// - ESPFC_BLE_PROFILE_SPEEDYBEE: SpeedyBee V2, 16 bit UUIDs, leaves more advertising space for the name,
//   Betaflight App only.
// Select with -DESPFC_BLE_PROFILE_SPEEDYBEE in build_flags. Clients cache GATT services per address,
// after switching the profile the device must be removed from the phone or BlueZ (bluetoothctl remove <MAC>).
// Profile definitions in Betaflight App: src/js/protocols/devices.ts and BetaflightBlePlugin.java (Android).
#if !defined(ESPFC_BLE_PROFILE_NUS) && !defined(ESPFC_BLE_PROFILE_SPEEDYBEE)
#define ESPFC_BLE_PROFILE_NUS
#endif

#if defined(ESPFC_BLE_PROFILE_NUS) && defined(ESPFC_BLE_PROFILE_SPEEDYBEE)
#error "Only one BLE profile can be selected"
#endif

// UUIDs are stored little endian, as they appear on air.
#if defined(ESPFC_BLE_PROFILE_NUS)
// Nordic UART Service 6e40000x-b5a3-f393-e0a9-e50e24dcca9e, RX 0002, TX 0003.
constexpr uint16_t UUID_LEN = ESP_UUID_LEN_128;
#define ESPFC_NUS_UUID(x) {0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, x, 0x00, 0x40, 0x6e}
const uint8_t serviceUuid[UUID_LEN] = ESPFC_NUS_UUID(0x01);
const uint8_t rxCharUuid[UUID_LEN] = ESPFC_NUS_UUID(0x02);
const uint8_t txCharUuid[UUID_LEN] = ESPFC_NUS_UUID(0x03);
#undef ESPFC_NUS_UUID
#elif defined(ESPFC_BLE_PROFILE_SPEEDYBEE)
// SpeedyBee V2, service 0xABF0, RX 0xABF1, TX 0xABF2.
constexpr uint16_t UUID_LEN = ESP_UUID_LEN_16;
const uint8_t serviceUuid[UUID_LEN] = {0xf0, 0xab};
const uint8_t rxCharUuid[UUID_LEN] = {0xf1, 0xab};
const uint8_t txCharUuid[UUID_LEN] = {0xf2, 0xab};
#endif

constexpr uint8_t ADV_TYPE_SERVICE =
    UUID_LEN == ESP_UUID_LEN_16 ? ESP_BLE_AD_TYPE_16SRV_CMPL : ESP_BLE_AD_TYPE_128SRV_CMPL;

constexpr uint16_t APP_ID = 0x55;
constexpr uint16_t LOCAL_MTU = 517;
constexpr uint16_t DEFAULT_MTU = 23;
constexpr uint16_t ATT_HEADER_LEN = 3;
constexpr size_t MAX_VALUE_LEN = 512;
constexpr size_t ADV_DATA_LEN = 31;
constexpr size_t RX_BUF_LEN = 1024;
constexpr size_t TX_BUF_LEN = 2048;
constexpr size_t TX_PACKETS_PER_UPDATE = 4;

enum AttrIndex
{
  IDX_SVC,
  IDX_RX_CHAR,
  IDX_RX_VAL,
  IDX_RX_CCC,
  IDX_TX_CHAR,
  IDX_TX_VAL,
  IDX_TX_CCC,
  IDX_COUNT,
};

Hal::BleClient client;

StaticStreamBuffer_t rxStruct;
uint8_t rxStorage[RX_BUF_LEN + 1];
StreamBufferHandle_t rxBuf = nullptr;

StaticStreamBuffer_t txStruct;
uint8_t txStorage[TX_BUF_LEN + 1];
StreamBufferHandle_t txBuf = nullptr;

uint8_t txChunk[MAX_VALUE_LEN];

bool started = false;
std::atomic<bool> enabled{true};
std::atomic<bool> connected{false};
std::atomic<bool> congested{false};
std::atomic<bool> rxNotify{false};
std::atomic<bool> txNotify{false};
std::atomic<uint16_t> connId{0};
std::atomic<uint16_t> mtu{DEFAULT_MTU};
esp_gatt_if_t gattsIf = ESP_GATT_IF_NONE;
esp_bd_addr_t remoteBda = {0};
uint16_t handles[IDX_COUNT] = {0};

uint8_t prepBuf[MAX_VALUE_LEN];
size_t prepLen = 0;
esp_gatt_rsp_t prepRsp;

uint8_t advData[ADV_DATA_LEN];
size_t advLen = 0;
esp_ble_adv_params_t advParams;

const uint16_t primaryServiceUuid = ESP_GATT_UUID_PRI_SERVICE;
const uint16_t charDeclUuid = ESP_GATT_UUID_CHAR_DECLARE;
const uint16_t cccdUuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
const uint8_t charProp = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_READ |
                         ESP_GATT_CHAR_PROP_BIT_NOTIFY;
const uint8_t cccdOff[2] = {0, 0};
uint8_t rxCcc[2] = {0, 0};
uint8_t txCcc[2] = {0, 0};

#define ESPFC_BLE_UUID(v) ESP_UUID_LEN_16, (uint8_t*)&(v)
#define ESPFC_BLE_PROFILE_UUID(v) UUID_LEN, (uint8_t*)(v)

// Standard NUS clients write to RX and subscribe to TX, Betaflight App does it the other way round for NUS,
// so both characteristics accept writes and notify, data goes out on whichever one has notifications enabled.
const esp_gatts_attr_db_t gattDb[IDX_COUNT] = {
    // clang-format off
    {{ESP_GATT_AUTO_RSP}, {ESPFC_BLE_UUID(primaryServiceUuid), ESP_GATT_PERM_READ, sizeof(serviceUuid), sizeof(serviceUuid), (uint8_t*)serviceUuid}},
    {{ESP_GATT_AUTO_RSP}, {ESPFC_BLE_UUID(charDeclUuid), ESP_GATT_PERM_READ, sizeof(charProp), sizeof(charProp), (uint8_t*)&charProp}},
    {{ESP_GATT_RSP_BY_APP}, {ESPFC_BLE_PROFILE_UUID(rxCharUuid), ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, MAX_VALUE_LEN, 0, nullptr}},
    {{ESP_GATT_AUTO_RSP}, {ESPFC_BLE_UUID(cccdUuid), ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, sizeof(rxCcc), sizeof(rxCcc), rxCcc}},
    {{ESP_GATT_AUTO_RSP}, {ESPFC_BLE_UUID(charDeclUuid), ESP_GATT_PERM_READ, sizeof(charProp), sizeof(charProp), (uint8_t*)&charProp}},
    {{ESP_GATT_RSP_BY_APP}, {ESPFC_BLE_PROFILE_UUID(txCharUuid), ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, MAX_VALUE_LEN, 0, nullptr}},
    {{ESP_GATT_AUTO_RSP}, {ESPFC_BLE_UUID(cccdUuid), ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, sizeof(txCcc), sizeof(txCcc), txCcc}},
    // clang-format on
};

#undef ESPFC_BLE_PROFILE_UUID
#undef ESPFC_BLE_UUID

bool isDataHandle(uint16_t handle)
{
  return handle == handles[IDX_RX_VAL] || handle == handles[IDX_TX_VAL];
}

void buildAdvData(const char* name)
{
  size_t i = 0;
  advData[i++] = 2;
  advData[i++] = ESP_BLE_AD_TYPE_FLAG;
  advData[i++] = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT;
  advData[i++] = sizeof(serviceUuid) + 1;
  advData[i++] = ADV_TYPE_SERVICE;
  std::memcpy(advData + i, serviceUuid, sizeof(serviceUuid));
  i += sizeof(serviceUuid);
  const size_t nameLen = std::min(std::strlen(name), ADV_DATA_LEN - i - 2);
  advData[i++] = nameLen + 1;
  advData[i++] = ESP_BLE_AD_TYPE_NAME_CMPL;
  std::memcpy(advData + i, name, nameLen);
  advLen = i + nameLen;

  advParams = {};
  advParams.adv_int_min = 0x40;
  advParams.adv_int_max = 0x80;
  advParams.adv_type = ADV_TYPE_IND;
  advParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  advParams.channel_map = ADV_CHNL_ALL;
  advParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
}

void handleWrite(esp_gatt_if_t gatts_if, const esp_ble_gatts_cb_param_t::gatts_write_evt_param& w)
{
  if (w.handle == handles[IDX_RX_CCC] || w.handle == handles[IDX_TX_CCC])
  {
    const bool notify = w.len >= 2 && (w.value[0] & 0x01);
    (w.handle == handles[IDX_RX_CCC] ? rxNotify : txNotify) = notify;
    return;
  }

  if (!isDataHandle(w.handle)) return;

  if (!w.is_prep)
  {
    xStreamBufferSend(rxBuf, w.value, w.len, 0);
    if (w.need_rsp) esp_ble_gatts_send_response(gatts_if, w.conn_id, w.trans_id, ESP_GATT_OK, nullptr);
    return;
  }

  esp_gatt_status_t status = ESP_GATT_OK;
  if (w.offset > MAX_VALUE_LEN)
  {
    status = ESP_GATT_INVALID_OFFSET;
  }
  else if (w.offset + w.len > MAX_VALUE_LEN)
  {
    status = ESP_GATT_INVALID_ATTR_LEN;
  }
  else
  {
    std::memcpy(prepBuf + w.offset, w.value, w.len);
    prepLen = std::max<size_t>(prepLen, w.offset + w.len);
  }

  if (!w.need_rsp) return;
  prepRsp = {};
  prepRsp.attr_value.handle = w.handle;
  prepRsp.attr_value.offset = w.offset;
  prepRsp.attr_value.auth_req = ESP_GATT_AUTH_REQ_NONE;
  if (status == ESP_GATT_OK)
  {
    prepRsp.attr_value.len = w.len;
    std::memcpy(prepRsp.attr_value.value, w.value, w.len);
  }
  esp_ble_gatts_send_response(gatts_if, w.conn_id, w.trans_id, status, &prepRsp);
}

void handleRead(esp_gatt_if_t gatts_if, const esp_ble_gatts_cb_param_t::gatts_read_evt_param& r)
{
  if (!r.need_rsp || !isDataHandle(r.handle)) return;
  prepRsp = {};
  prepRsp.attr_value.handle = r.handle;
  prepRsp.attr_value.offset = r.offset;
  prepRsp.attr_value.auth_req = ESP_GATT_AUTH_REQ_NONE;
  esp_ble_gatts_send_response(gatts_if, r.conn_id, r.trans_id, ESP_GATT_OK, &prepRsp);
}

void gapHandler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* param)
{
  if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT && enabled)
  {
    esp_ble_gap_start_advertising(&advParams);
  }
}

void gattsHandler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t* param)
{
  switch (event)
  {
    case ESP_GATTS_REG_EVT:
      if (param->reg.status != ESP_GATT_OK) return;
      gattsIf = gatts_if;
      esp_ble_gap_config_adv_data_raw(advData, advLen);
      esp_ble_gatts_create_attr_tab(gattDb, gatts_if, IDX_COUNT, 0);
      break;

    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
      if (param->add_attr_tab.status != ESP_GATT_OK || param->add_attr_tab.num_handle != IDX_COUNT) return;
      std::memcpy(handles, param->add_attr_tab.handles, sizeof(handles));
      esp_ble_gatts_start_service(handles[IDX_SVC]);
      break;

    case ESP_GATTS_CONNECT_EVT: {
      if (!enabled)
      {
        esp_ble_gap_disconnect(param->connect.remote_bda);
        break;
      }
      std::memcpy(remoteBda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
      connId = param->connect.conn_id;
      mtu = DEFAULT_MTU;
      congested = false;
      connected = true;
      esp_ble_conn_update_params_t cp = {};
      std::memcpy(cp.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
      cp.min_int = 0x06; // 7.5ms
      cp.max_int = 0x18; // 30ms
      cp.latency = 0;
      cp.timeout = 400; // 4s
      esp_ble_gap_update_conn_params(&cp);
      break;
    }

    case ESP_GATTS_DISCONNECT_EVT:
      connected = false;
      congested = false;
      rxNotify = false;
      txNotify = false;
      prepLen = 0;
      esp_ble_gatts_set_attr_value(handles[IDX_RX_CCC], sizeof(cccdOff), cccdOff);
      esp_ble_gatts_set_attr_value(handles[IDX_TX_CCC], sizeof(cccdOff), cccdOff);
      if (enabled) esp_ble_gap_start_advertising(&advParams);
      break;

    case ESP_GATTS_MTU_EVT:
      mtu = param->mtu.mtu;
      break;

    case ESP_GATTS_CONGEST_EVT:
      congested = param->congest.congested;
      break;

    case ESP_GATTS_WRITE_EVT:
      handleWrite(gatts_if, param->write);
      break;

    case ESP_GATTS_READ_EVT:
      handleRead(gatts_if, param->read);
      break;

    case ESP_GATTS_EXEC_WRITE_EVT:
      if (param->exec_write.exec_write_flag == ESP_GATT_PREP_WRITE_EXEC && prepLen)
      {
        xStreamBufferSend(rxBuf, prepBuf, prepLen, 0);
      }
      prepLen = 0;
      esp_ble_gatts_send_response(gatts_if, param->exec_write.conn_id, param->exec_write.trans_id, ESP_GATT_OK,
                                  nullptr);
      break;

    default:
      break;
  }
}

bool initStack()
{
  if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE)
  {
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
#if CONFIG_IDF_TARGET_ESP32
    esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    cfg.mode = ESP_BT_MODE_BLE;
#endif
    if (esp_bt_controller_init(&cfg) != ESP_OK) return false;
  }
  if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED)
  {
    if (esp_bt_controller_enable(ESP_BT_MODE_BLE) != ESP_OK) return false;
  }
  if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED)
  {
    if (esp_bluedroid_init() != ESP_OK) return false;
  }
  if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED)
  {
    if (esp_bluedroid_enable() != ESP_OK) return false;
  }
  return true;
}

} // namespace

namespace Hal {

BleClient* getBleClient()
{
  return &client;
}

bool Ble::begin(const char* name)
{
  if (started) return true;

  rxBuf = xStreamBufferCreateStatic(RX_BUF_LEN, 1, rxStorage, &rxStruct);
  txBuf = xStreamBufferCreateStatic(TX_BUF_LEN, 1, txStorage, &txStruct);
  buildAdvData(name);

  if (!initStack()) return false;
  if (esp_ble_gap_register_callback(gapHandler) != ESP_OK) return false;
  if (esp_ble_gatts_register_callback(gattsHandler) != ESP_OK) return false;
  if (esp_ble_gap_set_device_name(name) != ESP_OK) return false;
  esp_ble_gatt_set_local_mtu(LOCAL_MTU);

  started = esp_ble_gatts_app_register(APP_ID) == ESP_OK;
  return started;
}

void Ble::setEnabled(bool en)
{
  if (!started || enabled == en) return;
  enabled = en;
  if (en)
  {
    esp_ble_gap_start_advertising(&advParams);
    return;
  }
  esp_ble_gap_stop_advertising();
  if (connected) esp_ble_gap_disconnect(remoteBda);
}

bool Ble::isConnected()
{
  return connected;
}

void Ble::getStatus(BleStatus& status)
{
  status.active = started;
  status.enabled = enabled;
  status.connected = connected;
  status.mtu = mtu;
  const uint8_t* mac = status.active ? esp_bt_dev_get_address() : nullptr;
  if (mac)
  {
    snprintf(status.mac, sizeof(status.mac), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
  }
}

void Ble::completeTx()
{
  if (!started || xStreamBufferIsEmpty(txBuf)) return;

  if (!connected || !(txNotify || rxNotify))
  {
    xStreamBufferReset(txBuf);
    return;
  }

  const uint16_t handle = txNotify ? handles[IDX_TX_VAL] : handles[IDX_RX_VAL];
  const uint16_t conn = connId;
  const size_t maxLen = std::min<size_t>(sizeof(txChunk), mtu - ATT_HEADER_LEN);
  size_t packets = std::min<size_t>(TX_PACKETS_PER_UPDATE, esp_ble_get_cur_sendable_packets_num(conn));
  while (packets-- && !congested)
  {
    const size_t len = xStreamBufferReceive(txBuf, txChunk, maxLen, 0);
    if (!len) break;
    esp_ble_gatts_send_indicate(gattsIf, conn, handle, len, txChunk, false);
  }
}

void BleClient::begin(const SerialDeviceConfig& conf)
{
  // noop
}

void BleClient::updateBaudRate(int baud)
{
  // noop
}

int BleClient::available()
{
  if (!rxBuf) return 0;
  return xStreamBufferBytesAvailable(rxBuf) + (_peek >= 0 ? 1 : 0);
}

int BleClient::read()
{
  if (_peek >= 0)
  {
    const int c = _peek;
    _peek = -1;
    return c;
  }
  uint8_t c = 0;
  if (!rxBuf || !xStreamBufferReceive(rxBuf, &c, 1, 0)) return -1;
  return c;
}

size_t BleClient::readMany(uint8_t* c, size_t l)
{
  if (!l) return 0;
  size_t n = 0;
  if (_peek >= 0)
  {
    c[n++] = _peek;
    _peek = -1;
  }
  if (rxBuf && n < l) n += xStreamBufferReceive(rxBuf, c + n, l - n, 0);
  return n;
}

int BleClient::peek()
{
  if (_peek < 0) _peek = read();
  return _peek;
}

void BleClient::flush()
{
  Ble::completeTx();
}

size_t BleClient::write(uint8_t c)
{
  return write(&c, 1);
}

size_t BleClient::write(const uint8_t* c, size_t l)
{
  if (!txBuf || !connected) return 0;
  return xStreamBufferSend(txBuf, c, l, 0);
}

int BleClient::availableForWrite()
{
  if (!txBuf) return 0;
  return xStreamBufferSpacesAvailable(txBuf);
}

bool BleClient::isTxFifoEmpty()
{
  return !txBuf || xStreamBufferIsEmpty(txBuf);
}

} // namespace Hal

#endif

#endif
