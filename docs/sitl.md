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
| Sensors (gyro, accel, baro) from simulator state | todo |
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

## Sensors (next step)

Gyro, accelerometer and barometer are currently stubs, so the firmware sees no motion.
The plan is to add virtual sensor devices, available only for `ESPFC_SITL`, that read the latest `StatePacket` from `Link`
(accessed inside Hal through `Sitl::getLink()`) and feed the regular sensor pipeline, so the rest of the firmware is untouched.
Things to take care of:

- units: simulator sends rad/s and m/s^2 (SI), device drivers deliver raw sensor counts and scales,
- axes: simulator frame (ENU/NED) has to be mapped to the firmware body frame, check with synthetic data before flying,
- timing: the state arrives asynchronously from the 1 kHz loop, the last received value is used, no interpolation yet,
- baro: pressure is taken from the packet, temperature can be fixed.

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
