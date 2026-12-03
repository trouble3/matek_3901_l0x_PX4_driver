# Matek 3901-L0X PX4 Driver

A PX4 serial driver for the **Matek 3901-L0X** optical-flow and downward-ranging module, based on its MSPv2 sensor stream.

The driver publishes:

- `sensor_optical_flow` — optical-flow measurements.
- `distance_sensor` — range measurements.

The implementation in this directory has been reported by the project maintainer to run on **PX4 v1.18**. UART device names, board integration, and build configuration are board-specific; the example `/dev/ttyS2` below is the configuration used on the Holybro Kakute H7 setup, not a universal mapping.

## 1. Hardware and serial configuration

| Item | Configuration |
|---|---|
| Sensor | Matek 3901-L0X |
| Optical-flow sensor | PMW3901 |
| Range sensor | VL53L0X |
| Interface | UART |
| Baud rate | 115200 |
| Data format | 8 data bits, no parity, 1 stop bit (8N1) |
| Hardware flow control | Disabled |
| Example PX4 device | `/dev/ttyS2` |

Connect the module's UART TX to the flight controller's UART RX, UART RX to the flight controller's UART TX if required by the module/interface, and connect ground. Provide power according to the module manufacturer's electrical specifications.

**Important:** Confirm the actual PX4 device path for the selected board in its board configuration. On the Kakute H7 setup used during development, UART3 was released from its default console use and mapped to `/dev/ttyS2`. Do not assume UART3 is available on an unmodified board configuration.

## 2. Source files

| File | Purpose |
|---|---|
| `matek_3901_l0x.cpp` | PX4 `ScheduledWorkItem`, UART configuration and polling, frame dispatch, uORB publication, CLI commands and diagnostics |
| `msp_parser.hpp` | Message types, measurement structure, parser state and command identifiers |
| `msp_parser.cpp` | Byte-wise MSPv2 frame parser, CRC validation and payload decoding |
| `CMakeLists.txt` | PX4 module definition |
| `Kconfig` | Build-time driver configuration option |
| `module.yaml` | PX4 module parameter metadata, including `MATEK3901_EN` |

## 3. Protocol implemented by the parser

The parser recognizes the native MSPv2 frame layout:

```text
'$'  'X'  '<'  flags  command_L  command_H  size_L  size_H  payload  CRC8
```

The parser implementation uses:

- Header: `$X<`
- Flags: one byte
- Command: 16-bit little-endian
- Payload length: 16-bit little-endian
- CRC: CRC-8/DVB-S2, polynomial `0xD5`, initial value `0x00`, no reflection, XOR-out `0x00`
- CRC coverage: flags, command bytes, size bytes and payload

Sensor commands handled by this driver:

| Message | Command ID | Payload length | Payload layout |
|---|---:|---:|---|
| Rangefinder | `0x1F01` | 5 bytes | `quality` (`uint8`), `distance_mm` (`int32`, little-endian) |
| Optical flow | `0x1F02` | 9 bytes | `quality` (`uint8`), `motionX` (`int32`, little-endian), `motionY` (`int32`, little-endian) |

The parser rejects oversized payloads, unexpected payload lengths for these two commands, and frames with an invalid CRC. Valid MSPv2 frames for other command IDs are ignored.

This section documents what the **included parser code implements**. It should not be treated as a complete public specification for every Matek firmware revision.

## 4. PX4 integration

Copy this directory into the PX4 source tree:

```text
PX4-Autopilot/src/drivers/optical_flow/matek_3901_l0x/
```

The module's `CMakeLists.txt` declares:

```cmake
px4_add_module(
    MODULE drivers__optical_flow__matek_3901_l0x
    MAIN matek_3901_l0x
    SRCS
        matek_3901_l0x.cpp
        msp_parser.cpp
    MODULE_CONFIG
        module.yaml
    DEPENDS
)
```

The `Kconfig` option is:

```text
CONFIG_DRIVERS_OPTICAL_FLOW_MATEK_3901_L0X
```

Make sure the parent optical-flow driver CMake/Kconfig files in your PX4 v1.18 checkout include this module, following the integration pattern used by neighboring drivers. Then enable the option in the board configuration where applicable.

For example, the board `.px4board` configuration can contain:

```text
CONFIG_DRIVERS_OPTICAL_FLOW_MATEK_3901_L0X=y
```

The exact parent-file integration points can vary with the PX4 source tree. Check the corresponding files in the exact v1.18 checkout rather than assuming paths from another PX4 release.

## 5. Build

From the PX4-Autopilot directory, build the target board:

```sh
make <your_board>
```

For example, the development target used for this project is:

```sh
make holybro_kakuteh7_default
```

The build target must include the driver module and its Kconfig option.

## 6. Start, inspect and stop

Start the driver with the actual serial device path:

```sh
matek_3901_l0x start -d /dev/ttyS2
```

Inspect driver diagnostics:

```sh
matek_3901_l0x info
```

Inspect the uORB topics:

```sh
listener sensor_optical_flow
listener distance_sensor
uorb top
```

Stop the driver:

```sh
matek_3901_l0x stop
```

The module CLI supports:

```text
matek_3901_l0x start -d <serial_device>
matek_3901_l0x info
matek_3901_l0x stop
```

The UART file descriptor is opened, configured, read and closed from the `ScheduledWorkItem` work-queue context. This is intentional: it avoids using a file descriptor across different NuttX task-group contexts. The receive loop is non-blocking and schedules another run after approximately 1 ms when data was read, or 2 ms when no data was available. These are polling intervals, not guaranteed sensor output rates.

## 7. Published data and implementation details

### Optical flow: `sensor_optical_flow`

For each accepted optical-flow frame, the driver fills:

- `timestamp_sample` and `timestamp`
- `pixel_flow[0]` and `pixel_flow[1]`
- `integration_timespan_us`
- `quality`
- `distance_m` and `distance_available` when a recent valid range measurement is available
- `max_flow_rate`, `min_ground_distance` and `max_ground_distance`

The current source applies the following conversion:

```cpp
constexpr float MATEK_FLOW_SCALE = 0.0021f;
report.pixel_flow[0] = -static_cast<float>(measurement.flow_x) * MATEK_FLOW_SCALE;
report.pixel_flow[1] = -static_cast<float>(measurement.flow_y) * MATEK_FLOW_SCALE;
```

The scale and axis signs are implementation calibration values in this driver, not values specified by the MSP payload structure. Revalidate them if the Matek firmware, mounting orientation, or sensor configuration changes.

The driver does not receive gyro-integrated angle data in the decoded flow message. It therefore sets `delta_angle_available` to `false` and the `delta_angle` components to NaN. The driver also does not publish `vehicle_optical_flow`; that topic is produced downstream by PX4 estimator processing.

The flow publisher rejects measurements when the measured interval is below 1 ms or above 500 ms. The first flow frame establishes the timing reference and is not published.

### Range: `distance_sensor`

For each accepted range frame, the driver converts millimetres to metres and publishes:

- `current_distance`
- `signal_quality` scaled from the incoming 0–255 quality value to 0–100
- `type = MAV_DISTANCE_SENSOR_LASER`
- `orientation = ROTATION_DOWNWARD_FACING`
- `mode = MODE_ENABLED`

The current source rejects range measurements when quality is zero, distance is below 30 mm, or distance is above 2000 mm.

**Configuration detail to review:** the published `min_distance` field is currently set to `0.08 m`, while the input filter accepts values down to `0.03 m`. If the system is expected to use measurements between 30 mm and 80 mm, review this metadata and the physical sensor's valid measurement range together.

The driver uses a 27-degree value for both `h_fov` and `v_fov` in the current source. Verify this against the exact module/sensor specification and mounting arrangement before relying on it for precision applications.

## 8. Driver diagnostics

`matek_3901_l0x info` reports:

- UART device path and worker state
- Published flow and range packet counters
- Total received UART bytes and empty reads
- UART read errors and the last read error
- MSPv2 valid sensor frame count, CRC errors and malformed frame count
- UART file descriptor flags and associated `fcntl` error
- Last accepted range value and its quality
- Read performance and communication-error performance counters

Useful checks:

```sh
matek_3901_l0x info
uorb top
listener sensor_optical_flow
listener distance_sensor
```

`uorb top` reports the observed uORB publication rates. The driver's UART polling interval does **not** determine the sensor's actual frame rate. The actual rate depends on the frames emitted by the module and successfully decoded and accepted by the driver.

## 9. Bench validation before flight

Perform initial validation with propellers removed.

1. Confirm the correct UART device path and that the port is not simultaneously assigned to a console or another driver.
2. Confirm power, common ground and UART wiring.
3. Start the driver and check that UART byte count and valid MSP sensor frame counters increase.
4. Check that CRC errors and malformed-frame counters remain low or zero during normal operation.
5. Check `distance_sensor` against known distances, including the near and far ends of the intended operating range.
6. Move the sensor over a textured, stationary surface in each horizontal direction and observe `pixel_flow[0]` and `pixel_flow[1]`.
7. Check the sign convention against the vehicle body axes and the sensor's installed orientation.
8. Rotate the sensor without translating it. The current message does not provide gyro compensation, so rotational motion can affect the reported optical flow.
9. Verify `integration_timespan_us`, `quality`, `distance_available` and the uORB update rate under realistic operating conditions.

Do not enable EKF2 optical-flow fusion until the flow scale, signs, orientation, range validity and timing have been checked. After bench validation, proceed with restrained, low-altitude flight tests in a safe environment.

## 10. Startup on boot and parameter note

`module.yaml` contains metadata for the `MATEK3901_EN` boolean parameter. The driver source in this package does not itself read that parameter or automatically start the module. Automatic startup therefore requires a separate board startup-script integration (for example, a conditional start command in the appropriate board sensor-init script) and verification that the parameter is generated and available in the selected PX4 build.

Do not assume that adding the parameter metadata alone starts the driver at boot. Also ensure the UART is not claimed by the board console or another peripheral.

Add these code in the file ```text boards/holybro/kakuteh7/init/rc.board_sensors ```

```sh
# Matek 3901-L0X: PMW3901 optical flow + VL53L0X rangefinder
if param compare -s MATEK3901_EN 1
then
    echo "Starting Matek 3901-L0X on /dev/ttyS2"
    matek_3901_l0x start -d /dev/ttyS2
fi
```

## 11. Limitations

- This is a serial MSPv2 driver for the two sensor message IDs listed above; it is not a general-purpose MSP implementation.
- Flow scale and sign are specific to the current implementation and must be validated for the installed sensor orientation and firmware.
- No gyro-integrated angle data is available in the decoded flow message.
- Range quality, field-of-view and valid-distance metadata should be checked against the exact module firmware and hardware.
- A successful build and uORB publication do not by themselves establish estimator suitability or flight safety.

