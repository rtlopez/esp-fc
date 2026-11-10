# ESP-FC Wireless functions

Espressif modules have a built-in WiFi module that can be used for configuration and control.

## ESP-NOW control

ESP-NOW is a proprietary wireless communication protocol defined by Espressif, which enables direct, quick and low-power control of smart devices without the need for a router.

As there are no real transmitters using this protocol on the market, you have to build your own transmitter module first. If you already own an RC transmitter with a JR bay, you can use another ESP32 module. In this case, follow the [espnow-rclink-tx](https://github.com/rtlopez/espnow-rclink-tx) instructions.

In ESP-FC, you have to choose `SPI Rx (e.g. built-in Rx)` as the Receiver mode in the Receiver tab.

![ESP-FC ESP-NOW Receiver](/docs/images/bfc/bfc2_espnow_receiver.png)

Transmitter and receiver bind automatically after power up; you don't need to do anything. The recommended startup procedure is:
1. turn on the transmitter first
2. next, power up the receiver/flight controller

## Bluetooth LE configuration (ESP32-S3)

> [!NOTE]
> To use the BLE connection, enable the `SOFTSERIAL` feature. On ESP32-S3 the BLE link shows up as `SOFTSERIAL2` in the Ports tab, with the `MSP` function turned on by default. Unlike WiFi, BLE starts at boot and stays active. To disable it, clear all functions on `SOFTSERIAL2`, save and reboot.

The device is visible as `ESP-FC`. You can connect to it with the Betaflight App, and also with BLE UART terminal apps, for example nRF Toolbox or Serial Bluetooth Terminal.

- Desktop: use the Betaflight App in a Chromium based browser (Chrome, Edge). Choose `I can't find my Bluetooth device` from the port list, select `ESP-FC`, pair, and connect.
- Linux: Chromium does not enable Bluetooth for web pages by default, so the `I can't find my Bluetooth device` option is not shown. Enable `chrome://flags/#enable-experimental-web-platform-features` and restart the browser. For the Chromium snap, the `bluez` interface must also be connected (`sudo snap connect chromium:bluez`, check with `snap connections chromium`).
- Android: use the Betaflight App for Android, choose the Bluetooth port, and select `ESP-FC`.

> [!TIP]
> If the connection fails after a firmware update, remove `ESP-FC` from the paired devices on your phone or computer and add it again. On Linux, use `bluetoothctl remove <MAC>`.

CLI equivalent:
```
set serial_soft_1 1 115200 0
```

Arming is blocked while a BLE client is connected, the Betaflight App shows `MSP` as the reason. Bluetooth is turned off while the craft is armed, and any active connection is dropped. It turns on again automatically after disarm.

You can check the connection status by typing `ble` in the CLI tab. `STATUS` is `OFF` (BLE not started), `PAUSED` (armed), `ADVERTISING` (waiting for a connection), or `CONNECTED`.
```
ble
   MAC: 30:30:F9:6E:10:76
STATUS: ADVERTISING
   MTU: 23
```

## WiFi configuration

> [!IMPORTANT]
> This method no longer works on latest online betaflight-configurator. This is browser limitation.

> [!NOTE]
> To be able to configure the device using a WiFi connection, you need to enable the `SOFTSERIAL` function. WiFi can only be used to configure the device. While WiFi is active, it is not possible to arm the controller, and a reboot is required.

![Enable WiFi](/docs/images/bfc/bfc2_espnow_configuration.png)

WiFi starts its own access point if the board does not detect a receiver signal for at least 30 seconds (i.e. it stays in failsafe mode since boot). The name of this AP is `ESP-FC` and it is an open network. After connecting to this AP, choose `Manual Selection` and enter `tcp://192.168.4.1:1111`.

![Connect to ESP-FC AP](/docs/images/espfc_wifi_ap_connect.png)

You can also automatically connect ESP-FC to your home network. To achieve that, go to the CLI tab and enter your network name and password.
```
set wifi_ssid MY-HOME-NET
set wifi_pass MY-HOME-PASS
```
> [!NOTE]
> - The network name and password must not contain spaces.
> - ESP-NOW may not work when connected to a home network.

Then you can check the connection status by typing `wifi` in the CLI tab.
```
wifi 
ST IP4: tcp://0.0.0.0:1111
ST MAC: 30:30:F9:6E:10:74
AP IP4: tcp://192.168.4.1:1111
AP MAC: 32:30:F9:6E:10:74
```
In this mode, you need to find the IP address assigned by DHCP. The `ST IP4` line shows the address that you need to use in the configurator. If it shows `0.0.0.0`, the FC was not able to connect to the home network.
