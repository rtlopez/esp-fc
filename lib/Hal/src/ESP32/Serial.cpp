#if defined(ESP32)

#include "Hal/Serial.hpp"
#include "Hal/FastCode.hpp"
#include <Arduino.h>
#include <soc/soc_caps.h>
#if defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
#include "Hal/Gpio.hpp"
#include <hal/usb_serial_jtag_ll.h>
#include <soc/io_mux_reg.h>
#include <soc/usb_serial_jtag_reg.h>
#endif

#if ARDUINO_USB_MODE && defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
#define ESPFC_SERIAL_HWCDC
#endif

#if defined(ESPFC_HAL_USB_CDC) && !defined(ESPFC_SERIAL_HWCDC)
#include <tusb.h>
#endif

namespace {

static constexpr uint32_t SERIAL_UART_PARITY_NONE = 0B00000000;
static constexpr uint32_t SERIAL_UART_PARITY_EVEN = 0B00000010;
static constexpr uint32_t SERIAL_UART_PARITY_ODD = 0B00000011;

static constexpr uint32_t SERIAL_UART_NB_BIT_5 = 0B00000000;
static constexpr uint32_t SERIAL_UART_NB_BIT_6 = 0B00000100;
static constexpr uint32_t SERIAL_UART_NB_BIT_7 = 0B00001000;
static constexpr uint32_t SERIAL_UART_NB_BIT_8 = 0B00001100;

static constexpr uint32_t SERIAL_UART_NB_STOP_BIT_0 = 0B00000000;
static constexpr uint32_t SERIAL_UART_NB_STOP_BIT_1 = 0B00010000;
static constexpr uint32_t SERIAL_UART_NB_STOP_BIT_15 = 0B00100000;
static constexpr uint32_t SERIAL_UART_NB_STOP_BIT_2 = 0B00110000;

#if defined(ESPFC_HAL_USB_CDC) // Serial used for USB CDC
static Hal::SerialUsb usb;
#endif

#ifdef ESPFC_SERIAL_HWCDC
static constexpr int HWCDC_TX_BUFFER_SIZE = 256;
static bool usbTxPending = false;
#elif defined(ESPFC_HAL_USB_CDC)
static constexpr uint32_t USB_TX_STALL_TIMEOUT_US = 10000;
static bool usbTxStalled = false;
#endif

static Hal::SerialUart uart0(0);

#if SOC_UART_NUM > 1
static Hal::SerialUart uart1(1);
#endif

#if SOC_UART_NUM > 2
static Hal::SerialUart uart2(2);
#endif

} // namespace

static inline HardwareSerial& getPort(int index)
{
  switch (index)
  {
#if SOC_UART_NUM > 1
    case 1:
      return Serial1;
#endif
#if SOC_UART_NUM > 2
    case 2:
      return Serial2;
#endif
  }
#if defined(ESPFC_HAL_USB_CDC) // Serial used for USB CDC
  return Serial0;
#else
  return Serial;
#endif
}

namespace Hal {

static_assert(SERIAL_TX_BUF_LEN == SOC_UART_FIFO_LEN * 4);

SerialUart* getSerialUart(int index)
{
  switch (index)
  {
    case 0:
      return &uart0;
#if SOC_UART_NUM > 1
    case 1:
      return &uart1;
#endif
#if SOC_UART_NUM > 2
    case 2:
      return &uart2;
#endif
  }
  return nullptr;
}

static inline uint32_t targetSerialConfigFlags(const Hal::SerialDeviceConfig& conf)
{
  uint32_t sc = 0x8000000;
  // clang-format off
  switch(conf.data_bits)
  {
    case 8: sc |= SERIAL_UART_NB_BIT_8; break;
    case 7: sc |= SERIAL_UART_NB_BIT_7; break;
    case 6: sc |= SERIAL_UART_NB_BIT_6; break;
    case 5: sc |= SERIAL_UART_NB_BIT_5; break;
    default: sc |= SERIAL_UART_NB_BIT_8; break;
  }
  switch(conf.parity)
  {
    case SDC_SERIAL_PARITY_EVEN: sc |= SERIAL_UART_PARITY_EVEN; break;
    case SDC_SERIAL_PARITY_ODD:  sc |= SERIAL_UART_PARITY_ODD;  break;
    default: sc |= SERIAL_UART_PARITY_NONE; break;
  }
  switch(conf.stop_bits)
  {
    case SDC_SERIAL_STOP_BITS_2:  sc |= SERIAL_UART_NB_STOP_BIT_2;  break;
    case SDC_SERIAL_STOP_BITS_15: sc |= SERIAL_UART_NB_STOP_BIT_15; break;
    case SDC_SERIAL_STOP_BITS_1:  sc |= SERIAL_UART_NB_STOP_BIT_1;  break;
    case SDC_SERIAL_STOP_BITS_0:  sc |= SERIAL_UART_NB_STOP_BIT_0;  break;
    default: break;
  }
  // clang-format on
  return sc;
}

void SerialUart::begin(const SerialDeviceConfig& conf)
{
  uint32_t sc = targetSerialConfigFlags(conf);
  getPort(_index).end();
  getPort(_index).setTxBufferSize(SERIAL_TX_BUF_LEN);
  getPort(_index).begin(conf.baud, sc, conf.rx_pin, conf.tx_pin, conf.inverted);
}

void SerialUart::updateBaudRate(int baud)
{
  getPort(_index).updateBaudRate(baud);
}

int FAST_CODE_ATTR SerialUart::available()
{
  return getPort(_index).available();
}

int FAST_CODE_ATTR SerialUart::read()
{
  return getPort(_index).read();
}

size_t FAST_CODE_ATTR SerialUart::readMany(uint8_t* c, size_t l)
{
  return getPort(_index).read((char*)c, l);
}

int FAST_CODE_ATTR SerialUart::peek()
{
  return getPort(_index).peek();
}

void SerialUart::flush() {}

size_t FAST_CODE_ATTR SerialUart::write(uint8_t c)
{
  return getPort(_index).write(c);
}

size_t FAST_CODE_ATTR SerialUart::write(const uint8_t* c, size_t l)
{
  return getPort(_index).write(c, l);
}

int FAST_CODE_ATTR SerialUart::availableForWrite()
{
  return getPort(_index).availableForWrite();
}

bool FAST_CODE_ATTR SerialUart::isTxFifoEmpty()
{
  return getPort(_index).availableForWrite() >= 0xff;
}

#if defined(ESPFC_HAL_USB_CDC)

SerialUsb* getSerialUsb()
{
  return &usb;
}

void SerialUsb::begin(const SerialDeviceConfig& conf)
{
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE
  Serial.setTxBufferSize(SERIAL_TX_BUF_LEN);
#endif
  Serial.begin(conf.baud);
}

void SerialUsb::reenumerate()
{
#if defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
  Gpio::pinMode(USB_DP_GPIO_NUM, Gpio::Output);
  Gpio::digitalWrite(USB_DP_GPIO_NUM, Gpio::Low);

  delay(200);

  Gpio::digitalWrite(USB_DP_GPIO_NUM, Gpio::High);
  Gpio::pinMode(USB_DP_GPIO_NUM, Gpio::Input);
  SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
#endif
}

void SerialUsb::updateBaudRate(int baud)
{
  // noop
}

int FAST_CODE_ATTR SerialUsb::available()
{
  return Serial.available();
}

int FAST_CODE_ATTR SerialUsb::read()
{
  return Serial.read();
}

size_t FAST_CODE_ATTR SerialUsb::readMany(uint8_t* c, size_t l)
{
  return Serial.read((char*)c, l);
}

int FAST_CODE_ATTR SerialUsb::peek()
{
  return Serial.peek();
}

void SerialUsb::flush() {}

size_t FAST_CODE_ATTR SerialUsb::write(uint8_t c)
{
  return write(&c, 1);
}

size_t FAST_CODE_ATTR SerialUsb::write(const uint8_t* c, size_t l)
{
#ifdef ESPFC_SERIAL_HWCDC
  usbTxPending = true;
  return Serial.write(c, l);
#else
  // USBCDC::write drops all data until the host asserts DTR (tud_cdc_connected).
  // Fill the TinyUSB TX FIFO directly, the host gets it once it polls the IN endpoint.
  // The FIFO is only 64 bytes, so wait for space, but give up if the host stops reading.
  size_t sent = 0;
  uint32_t lastProgress = micros();
  while (sent < l && tud_mounted())
  {
    size_t space = tud_cdc_n_write_available(0);
    if (space)
    {
      usbTxStalled = false;
      size_t chunk = space < l - sent ? space : l - sent;
      sent += tud_cdc_n_write(0, c + sent, chunk);
      lastProgress = micros();
      continue;
    }
    tud_cdc_n_write_flush(0);
    if (usbTxStalled || micros() - lastProgress > USB_TX_STALL_TIMEOUT_US)
    {
      usbTxStalled = true;
      break;
    }
  }
  tud_cdc_n_write_flush(0);
  return sent;
#endif
}

int FAST_CODE_ATTR SerialUsb::availableForWrite()
{
#ifdef ESPFC_SERIAL_HWCDC
  return Serial.availableForWrite();
#else
  return tud_cdc_n_write_available(0);
#endif
}

bool FAST_CODE_ATTR SerialUsb::isTxFifoEmpty()
{
  return true;
}

// Workarounds for HWCDC TX stalls, both released only by the next write:
// - queued data left in the ring buffer with IN_EMPTY interrupt disabled,
// - transfer ending with a full 64-byte packet kept by the host until a zero-length packet.
void FAST_CODE_ATTR SerialUsb::completeTx()
{
#ifdef ESPFC_SERIAL_HWCDC
  if (!usbTxPending || !Serial.isPlugged()) return;
  if (Serial.availableForWrite() < HWCDC_TX_BUFFER_SIZE)
  {
    usb_serial_jtag_ll_txfifo_flush();
    usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
    return;
  }
  if (!usb_serial_jtag_ll_txfifo_writable()) return;
  usb_serial_jtag_ll_txfifo_flush();
  usbTxPending = false;
#endif
}

#endif // defined(ESPFC_HAL_USB_CDC)

} // namespace Hal

#endif // ESP32
