# SITL (software in the loop) - work in progress

Run the firmware as a host process and fly it in the [Gazebo](https://gazebosim.org/) simulator.
Everything, including the Gazebo GUI, runs in Docker. Linux only.

## Status

| Part | State |
|------|-------|
| Gazebo Harmonic in Docker with GUI | done |
| `env:sitl` firmware build (`Hal::Sitl`) | builds and runs, loop at 1 kHz |
| UDP link firmware <-> Gazebo (`Hal::Sitl::Link`) | state/rc received, motors sent |
| Motor output | done, `EscDriverSitl` sends `MotorPacket` |
| Sensors (gyro, accel, baro) from simulator state | done, `GyroSitl`, `BaroSitl` |
| RC input from simulator | todo |
| Gazebo plugin and quad model | todo |

## Structure

```
 Gazebo (docker, espfc-sim)  <-- UDP -->  firmware (env:sitl, host process)  <-- TCP --> Configurator (MSP)
   world + quad model                        Espfc + Hal::Sitl
   plugin: IMU/pose out, motors in
```

- `env:sitl` builds the regular firmware for `platform = native` with `-DESPFC_SITL`.
- `lib/Hal/src/Sitl/` is the SITL backend of `Hal`, independent from `lib/Hal/src/Native` (unit tests only).
  Guarded with `ESPFC_SITL`, `Time.cpp` provides `millis()`, `micros()`, `delay()` on top of `std::chrono`.
- `Hal/Sitl.hpp` is the only public entry point: `Hal::Sitl::begin()` is called before `setup()`, `Hal::Sitl::run(loop, rateHz)` calls `loop()` at a fixed rate.
  Internals (`EventLoop` on epoll, `UdpSocket`, `PeriodicTimer` on timerfd, `Link`) are private to `lib/Hal/src/Sitl/`.
  The same epoll loop is meant to serve other channels later (e.g. MSP over TCP).
- `lib/Hal/include/Hal/Sitl/Protocol.hpp` holds the packet structs shared with the simulator plugin.
- `lib/Espfc/src/Target/TargetSitl.h` is the virtual board definition.
- `src/main.cpp` provides `main()` for `ESPFC_SITL`.
- `docker/sim/Dockerfile` is the Gazebo image (Ubuntu 24.04, `gz-harmonic`, Mesa, Qt SVG, cmake and g++ for the plugin).
- `docker-compose.yml`, service `sim` (profile `sim`): host network, `/dev/dri` and X11 socket passed through, `./sim` mounted as `/sim`,
  volume `sim-home` keeps the Fuel model cache.
- `sim/` holds worlds, models and (planned) the Gazebo plugin.

### Protocol

Binary structs over UDP, modelled after Betaflight SITL (no framing, no versioning, receiver checks `sizeof`):

| Port | Direction | Payload |
|------|-----------|---------|
| 9002 | FC -> sim | motors, `float[4]` in 0..1 |
| 9003 | sim -> FC | state: timestamp, gyro, accel, quaternion, velocity, position, pressure (`double`) |
| 9004 | sim -> FC | RC channels: timestamp + `uint16[16]` |

MSP is planned over TCP, so the Configurator can connect.
The structures must be shared between firmware and plugin, so the layout stays identical.

## Sensors

`GyroSitl` (gyro and accelerometer) and `BaroSitl` are virtual devices available only for `ESPFC_SITL`.
`Hardware.cpp` selects them instead of bus detection. They read the latest `StatePacket` through `Hal::Sitl::state()`
(gravity at rest until the first packet) and use a `NullBus` placeholder, because the firmware expects every device to have a bus.

- Units: SI values from the simulator are converted to raw `int16` using the fixed scales of the sensors (2000 dps, 16 g),
  see `Device/Sitl/SensorConvert.hpp`, covered by `test/test_sitl`.
- Axes: the simulator sends the body frame as x forward, y left, z up. The mapping to the firmware frame is `mapAxes()`,
  currently identity. Roll and pitch were checked to be consistent between gyro and accelerometer, yaw needs a magnetometer to verify.
- Timing: last received state is used, no interpolation. Gyro rate is reported as 1 kHz.
- Baro: pressure comes from the packet (the plugin has to compute it from altitude), temperature is fixed.
  The baro is used only when `baro_dev` is not `NONE` (the default), like on real boards.
- No magnetometer yet.

## Commands

```
pio run -e sitl              # build firmware SITL
.pio/build/sitl/program      # run it, listens on UDP 9003/9004, sends motors to 127.0.0.1:9002
bin/sim.sh                   # Gazebo with GUI in Docker, default world quadcopter.sdf
bin/sim.sh <world.sdf>       # other world, looked up in gz-sim resources and ./sim
docker compose --profile sim build sim   # rebuild the Gazebo image only
docker compose --profile sim run --rm sim bash   # shell inside the image
```

`bin/sim.sh` detects `video` and `render` group ids and uses `XAUTHORITY`. GUI goes through X11 (XWayland works).
On first run the X3 UAV model is downloaded from Gazebo Fuel, so internet access is needed.
Set `VIDEO_GID` / `RENDER_GID` manually when running `docker compose` without the script.
