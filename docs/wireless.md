# ESP-FC Wireless functions

Espressif modules have a built-in WiFi module that can be used for configuration and control.

## WiFi configuration

> [!NOTE]
> To be able to configure device using WiFi connection, you need to enable `SOFTSERIAL` function. WiFi function can only be used to configure device. Whilst WiFi is active, it is not possible to ARM controller and reboot is required.

![Enable WiFi](/docs/images/espfc_wifi_ap_enable.png)

WiFi will start its own Access-Point if board will not detect receiver signal for at least 30 seconds (stay in failsafe mode since boot). Name of this AP is `ESP-FC` and it is open network. If you connect to this AP, then choose `Manual Selection` and type `tcp://192.168.4.1:1111` 

![Connect to ESP-FC AP](/docs/images/espfc_wifi_ap_connect.png)

You can also automatically connect ESP-FC to your home network. To achive that, go to the CLI tab, and enter your network name and secret.
```
set wifi_ssid MY-HOME-NET
set wifi_pass MY-HOME-PASS
```
> [!NOTE]
> Network name and pass must not contains spaces.

then you can check status of connection by typing `wifi` in CLI tab.
```
wifi 
ST IP4: tcp://0.0.0.0:1111
ST MAC: 30:30:F9:6E:10:74
AP IP4: tcp://192.168.4.1:1111
AP MAC: 32:30:F9:6E:10:74
```
In this mode you need to discover IP address granted by DHCP. In line `ST IP4` is the address that you need to use in configurator. If there is `0.0.0.0`, that means that FC was not able to connect to home network.

## Bluetooth LE configuration (ESP32-S3)

> [!NOTE]
> To use the BLE connection, enable the `SOFTSERIAL` feature. On ESP32-S3 the BLE link shows up as `SOFTSERIAL2` in the Ports tab, with the `MSP` function turned on by default. Unlike WiFi, BLE starts at boot and stays active. Turn off `MSP` on `SOFTSERIAL2` to disable it.

The device is visible as `ESP-FC`. You can connect to it with the Betaflight App, and also with BLE UART terminal apps, for example nRF Toolbox or Serial Bluetooth Terminal.

- Desktop: use the Betaflight App in a Chromium based browser (Chrome, Edge). Choose `I can't find my Bluetooth device` from the port list, select `ESP-FC`, pair, and connect.
- Linux: Chromium does not enable Bluetooth for web pages by default, so the `I can't find my Bluetooth device` option is not shown. Enable `chrome://flags/#enable-experimental-web-platform-features` and restart the browser. For the Chromium snap, the `bluez` interface must also be connected (`snap connections chromium`).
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

> [!NOTE]
> ESP32-S3 firmware with Bluetooth uses a different flash layout, with less space for blackbox logs. Flash the full (merged) image when you upgrade.

## ESP-NOW control

ESP-NOW is a proprietary wireless communication protocol defined by Espressif, which enables the direct, quick and low-power control of smart devices, without the need of a router. 

As there are no real transmitters usng this protocol on the market, you have to build your own transmitting module first. If you alredy own RC transmitter with JR bay, you can use another ESP32 module. In this case follow [espnow-rclink-tx](https://github.com/rtlopez/espnow-rclink-tx) instructions.

In ESP-FC you have to choose `SPI Rx (e.g. built-in Rx)` as Receiver mode in Receiver tab.

![ESP-FC ESP-NOW Reciever](/docs/images/espfc_receiver.png)

Transmitter and receiver binds automatically after power up, you don't need to do anything. Recomended startup procedure is:
1. turn on transmitter first
2. next power up receiver/flight controller
