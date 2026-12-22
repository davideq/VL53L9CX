Arduino library to support the VL53L9CX Time-of-Flight 3D LiDAR ranging sensor over I2C or I3C.

## API

The sensor is driven through the `VL53L9Sensor` class, bound to an I2C (`TwoWire`) or I3C (`I3CBus`) instance:

```cpp
VL53L9Sensor sensor(&Wire, XSHUT_PIN);               // I2C
VL53L9Sensor sensor(&I3C, XSHUT_PIN);                // I3C
VL53L9Sensor sensor(&Wire, XSHUT_PIN, SYNC_IN_PIN);  // optional SYNC_IN pin
```

The XSHUT and SYNC_IN pins are optional (`-1` if not connected), but connecting XSHUT is recommended: the sensor can only be booted after a reset, so without XSHUT `init()` succeeds only after a power-up of the sensor, not after a reset of the board alone. The sensor is addressed at its default address 0x29, which can be changed with `setComConfig()`.

A typical acquisition sequence is:

- `begin()` to configure the XSHUT and SYNC_IN pins and reset the sensor
- on I3C only, the dynamic address assignment on the bus (SETDASA or ENTDAA), then `setDynAddress()` to give the assigned address to the library
- `init()` to boot the sensor
- `setProfile()` to apply one of the predefined ranging profiles of `g_ranging_profiles[]`
- `start()`, then `triggerFrame()`, `pollFrame()` and `getFrame()` to acquire a frame
- `parseFrame()` to access the per-pixel distance (mm), amplitude and ambient maps

The data returned by the library are raw data: they are not post-processed. The depth points are radial distances and are not filtered by any algorithm, so incorrect pixels may still be present in the output. ST provides a middleware library for the post-processing of the VL53L9CX data in the [STSW-IMG054](https://www.st.com/en/embedded-software/stsw-img054.html) software package.

For more information on this post-processing library, a tuning guide is available in the technical note [VL53L9CX postprocessing pipeline](https://www.st.com/resource/en/technical_note/tn1641-vl53l9cx-postprocessing-pipeline-stmicroelectronics.pdf).

## Binning and memory

The binning factor groups adjacent pixels: a lower binning gives a higher resolution, but needs a larger buffer to store the raw frame. Select it with `VL53L9_BINNING` at the top of the examples.

| Binning | Resolution | Raw frame buffer |
|---------|------------|------------------|
| 2       | 54 x 42    | 14842 bytes      |
| 4       | 24 x 20    | 3844 bytes       |
| 6       | 18 x 14    | 1738 bytes       |
| 8       | 12 x 10    | 880 bytes        |
| 12      | 8 x 6      | 516 bytes        |
| 24      | 4 x 4      | 204 bytes        |

On boards with little RAM, use a higher binning.

## Examples

The examples are based on the STEVAL-VL53L9 evaluation board, connected to the Nucleo board with wires as follows:

- pin 1 (GND) to GND
- pin 2 (SDA) to D14
- pin 3 (SCL) to D15
- pin 4 (AP_CLK) not connected
- pin 5 (XSHUT) to D1
- pin 6 (INTR) not connected
- pin 7 (SYNC_IN) not connected
- pin 8 (P3V3) to 3V3

There are 2 examples with the VL53L9CX library. Both read the raw distance of each pixel, in mm, and print the distance map as ASCII art:

- VL53L9_HelloWorld_I2C: communication over I2C.
- VL53L9_HelloWorld_I3C: communication over I3C, assigning a dynamic address with SETDASA.

The map is redrawn in place with ANSI escape codes.

## Serial terminal settings

Use a serial terminal such as Tera Term, configured as follows:

- Speed: 921600 baud
- Data: 8 bits, no parity, 1 stop bit
- New-line, Receive: CR

The Arduino IDE Serial Monitor does not support ANSI escape codes. To use it, set `VL53L9_ANSI_TERMINAL` to `0` at the top of the sketch to get a plain scrolling output.

## Documentation

You can find the source files at [https://github.com/stm32duino/VL53L9CX](https://github.com/stm32duino/VL53L9CX)

The VL53L9CX datasheet is available at [https://www.st.com/resource/en/datasheet/vl53l9cx.pdf](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf)
