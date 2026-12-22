# SITL (software in the loop) - work in progress

Run the firmware as a host process and fly it in the [Gazebo](https://gazebosim.org/) simulator.
Everything, including the Gazebo GUI, runs in Docker. Linux only.

## Status

| Part | State |
|------|-------|
| Gazebo Harmonic in Docker with GUI | done |
| `env:sitl` firmware build (`Hal::Sitl`) | builds and runs, timer tick at 4 kHz, gyro/loop gated to 1 kHz |
| UDP link firmware <-> Gazebo (`Hal::Sitl::Link`) | state/rc received, motors sent |
| Motor output | done, `EscDriverSitl` sends `MotorPacket` |
| Sensors (gyro, accel, baro) from simulator state | done, `GyroSitl`, `BaroSitl` |
| RC input (`InputSitl`, UDP 9004) | done |
| MSP over TCP 5761 (Configurator) | done |
| Joystick bridge `sim/tools/rc_bridge.py` | done, in Docker |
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
  It is enabled in `sim/config/sitl.cli` (`baro_dev AUTO`), the firmware default is no baro.
- No magnetometer yet.

## MSP over TCP

The firmware listens on `127.0.0.1:5761` (loopback only) and serves MSP on its first serial port, so the Betaflight Configurator can connect.
Use the desktop Configurator, manual connection, `tcp://127.0.0.1:5761`. One client at a time, a new connection replaces the previous one.
Without a client the output is dropped. Implemented by `TcpSerial` on the same epoll loop, exposed to the firmware as `Hal::SerialUart` 0.

`env:sitl` is built with `-funsigned-char` like the embedded targets, the MSP parser takes `char` and breaks on bytes above 127
(commands like `MSP_STATUS_EX` got no answer and the Configurator hung).
The Configurator may report that the accelerometer is not calibrated: the firmware does so while the accel bias is exactly zero,
which stays true for an ideal simulated accelerometer even after calibration. A real Gazebo IMU has a small offset, so it clears there.

SITL specific settings (PWM output so the motors can arm, baro, modes) are not compile-time defaults, they live in
`sim/config/sitl.cli`, see [Startup CLI script](#startup-cli-script).

## RC input

`InputSitl` is an `InputDevice` that always replaces serial/PPM receivers in the SITL build.
It exposes the 16 channels of the last `RcPacket` (us, AETR order: roll, pitch, throttle, yaw, aux1...), so mapping, modes,
arming and failsafe work like with a real receiver. `sim/config/sitl.cli` sets the modes: ARM and AIRMODE on aux1 (above 1300),
ANGLE on aux2 (above 1300), ALTHOLD on aux2 (above 1700).

- Before the first packet nothing is reported (throttle low, sticks centered).
- No packet for 100 ms reports signal loss every 20 ms, so failsafe works. A new packet restores the link.
- The source is anything that sends `RcPacket` to UDP 9004, only one sender at a time. Joystick and scripted senders are interchangeable.

### Joystick bridge

`sim/tools/rc_bridge.py` reads a joystick with evdev and sends `RcPacket` at 100 Hz. It runs in the `sim` image,
`/dev/input` is passed to the container, so plug in the joystick before starting it. Your user must be in the `input` group.

```
bin/rc.sh --list                 # joysticks and axes
bin/rc.sh                        # first joystick with 4+ axes, default mapping
bin/rc.sh --name Radiomaster -v  # select by name, print channels
bin/rc.sh --map "roll=ABS_X,pitch=-ABS_Y,throttle=-ABS_Z,yaw=ABS_RZ" --aux "aux1=BTN_TRIGGER"
```

Mappings live in `sim/config/rc_presets.json`, each preset has `match` (device name substring), `axes` and `aux`.
Without `--preset` the first joystick matching a preset is used with that preset, otherwise the default mapping
(generic gamepad, mode 2: left stick throttle/yaw, right stick roll/pitch). `--map` and `--aux` override the preset.

```
bin/rc.sh --preset radiomaster   # RC transmitter in USB joystick mode
bin/rc.sh --preset gamepad       # DragonRise gamepad
```

In `axes` a leading `-` inverts an axis. In `aux`, `BTN_*` is a button that toggles the channel between 1000 and 2000
(default: aux1 `BTN_SOUTH` is arm, aux2 `BTN_EAST` is angle), `ABS_*` maps an axis (e.g. a switch on a transmitter)
directly to the channel. Axes missing on the device are skipped with a warning.
The `radiomaster` preset assumes the EdgeTX default channel order (AETR on the first four channels, switches after them),
check it with `--list` and `-v` and adjust.
When the joystick disconnects the bridge exits, the firmware goes into failsafe.

`bin/sim-rc.sh [rc_bridge.py args]` starts the firmware, the Gazebo GUI and the joystick bridge together, the manual
counterpart of `bin/sim-flight.sh`. Ctrl+C stops everything.

### Startup CLI script

`--cli <file>` feeds the file to the CLI as a non-interactive session right after the config is loaded,
before serial ports, sensors and the mixer are initialized. It is the place for `set` commands that should
be part of the simulated model, one command per line, `#` starts a comment. Command output goes to stdout,
so typos are reported as `param not found`.

```
# sim/config/quadx.txt
set mixer_type QUADX
set input_min 1000
set input_max 2000
```

`bin/sim-flight.sh` always runs the firmware with `sim/config/sitl.cli`, which currently sets
`set pid_sync 1` so the pid loop runs at the full 1 kHz gyro rate.

## Smoke test

`python3 sim/tools/sitl_smoke.py [program]` starts the firmware, plays the simulator (state and rc over UDP) and checks MSP over TCP,
sensors, arming, motor output and a clean exit. It uses `sim/config/smoke.cli`, the same as `sitl.cli` but without
blackbox logging to a file. Run it after `pio run -e sitl`.

## Commands

```
pio run -e sitl              # build firmware SITL
.pio/build/sitl/program      # run it, listens on UDP 9003/9004, sends motors to 127.0.0.1:9002
.pio/build/sitl/program --cli <file>   # run CLI commands from <file> right after config load,
                                     # before the rest of initialization (output on stdout)
bin/sim.sh                   # Gazebo with GUI in Docker, default world quadcopter.sdf
bin/rc.sh                    # joystick bridge (needs the firmware or any UDP 9004 listener)
bin/sim.sh <world.sdf>       # other world, looked up in gz-sim resources and ./sim
docker compose --profile sim build sim   # rebuild the Gazebo image only
docker compose --profile sim run --rm sim bash   # shell inside the image
```

`bin/sim.sh` detects `video` and `render` group ids and uses `XAUTHORITY`. GUI goes through X11 (XWayland works).
The GUI layout and initial camera come from `sim/config/gui.config` (copy of the Gazebo default, `camera_pose` changed).
`SIM_FOLLOW=<model>` makes the camera follow the model from the start, offset from `SIM_FOLLOW_OFFSET="x y z"`
(default `-4 0 2`, relative to the model in the world frame); `bin/sim-flight.sh` and `bin/sim-rc.sh` follow `espfc_quad`.
On first run the X3 UAV model is downloaded from Gazebo Fuel, so internet access is needed.
Set `VIDEO_GID` / `RENDER_GID` manually when running `docker compose` without the script.

## Gazebo plugin

`sim/plugin/` contains a Gazebo system plugin (`espfc::EspFcSitlPlugin`), built with CMake inside the `espfc-sim` image.
It includes `Hal/Sitl/Protocol.hpp` from the firmware tree (mounted read-only at `/opt/espfc/include`).
It sends a `StatePacket` to UDP 9003 after every simulation step (gyro and accel in the body frame FLU, accel as specific
force, pressure from the ISA formula) and receives `MotorPacket` on UDP 9002. Each motor produces thrust `max_thrust * m^2` along body z (first-order lag, `time_constant`) and a reaction yaw torque
`torque_coeff * thrust`. Motors are in the firmware QUADX order (RR, FR, RL, FL), spin directions chosen so the firmware yaw mixer is stable (RR and FL clockwise, FR and RL counter-clockwise).
Plugin parameters (`max_thrust`, `torque_coeff`, `arm_length`, `time_constant`) are set in the model SDF. The link is the model's canonical link, or `<link_name>` if given.

```bash
bin/sim-build.sh                                   # -> sim/plugin/build/libEspFcSitlPlugin.so
bin/sim.sh espfc_quad.sdf                          # ground plane + sim/models/espfc_quad (0.6 kg, 8 N per motor)
```

Plugin usage in SDF, inside a `<model>`:

```xml
<plugin filename="libEspFcSitlPlugin.so" name="espfc::EspFcSitlPlugin"/>
```

## Closed-loop test

`bin/sim-flight.sh` runs the whole demo with the Gazebo GUI (firmware, world and `flight_test.py`), Ctrl+C stops it.
The manual steps are below.

`sim/tools/flight_test.py [scenario]` sends RC over UDP following a scenario file (default `sim/scenarios/hover.fly`:
aux1 = arm, aux2 = 1500 for angle mode, throttle ramp, yaw, hover, cut) and prints altitude, attitude, motors and arming
blockers read over MSP. Start the firmware first, then the headless simulator:

```bash
.pio/build/sitl/program --cli sim/config/sitl.cli &
docker compose --profile sim run --rm sim gz sim -s -r --iterations 25000 espfc_quad.sdf &
sim/tools/flight_test.py sim/scenarios/hover.fly
```

### Scenario format

One line is one stage, `#` starts a comment:

```
<duration_s> [channel=value[~transition]] ...
```

- channels: `roll pitch thr yaw`, `arm` (= `aux1`), `angle` (= `aux2`), `aux1`..`aux12`, `ch1`..`ch16`
- values: 1000..2000 or `lo` (1000), `mid` (1500), `hi` (2000)
- transition: none is a step, `~<s>` is linear, `~smooth:<s>` is smoothstep, over the given time from the start of the stage,
  must not be longer than the stage
- a channel not listed in a stage keeps its value, the initial state is roll/pitch/yaw = mid, throttle and aux = lo

```
4                         # idle
1       arm=hi angle=mid  # arm, angle mode
2       thr=1410~1.64     # throttle ramp
3       yaw=1550~smooth:0.5
```

The parser is covered by `python3 -m unittest discover -s tools/python -p 'test_*.py'` (scenario and MSP frame tests, package `tools/python/espfc_sim` and `tools/python/espfc_msp`).

Notes:
- Do not start the firmware long before the RC source. Without RC frames for `rescue_config_delay` (30 s) the firmware enters
  rescue config mode and stays disarmed (`REBOOT_REQUIRED`) until restarted.
- With the modes from `sim/config/sitl.cli`, aux2 above 1700 enables ALTHOLD, use 1300-1700 for plain angle mode.
