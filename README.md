# BMI160 on Jetson Orin Nano

A minimal C11 Linux example that initializes one BMI160 over hardware SPI and
prints accelerometer and gyroscope samples. The application is in
[`src/bmi160_spi.c`](src/bmi160_spi.c); Bosch's C driver is kept unchanged in
[`third_party/BMI160_SensorAPI`](third_party/BMI160_SensorAPI).

## Wiring

For the NVIDIA Orin Nano developer kit carrier, use these **physical 40-pin header
numbers**, not GPIO line offsets or BCM numbers. Check the pinout for a different
carrier before connecting it.

| Jetson header | BMI160 primary interface |
| --- | --- |
| Pin 19, MOSI | SDI / SDA / SDx |
| Pin 21, MISO | SDO / SA0 |
| Pin 23, SCK | SCK / SCL / SCx |
| Pin 24, CS0 | CS / CSB |
| Pin 6, GND | GND |
| Pin 1, 3.3 V | VDD and VDDIO, or a breakout's verified 3.3 V supply input |

Power off before wiring. Use 3.3 V logic. Check your breakout's schematic and
regulator/level-shifter requirements before connecting its supply; do not apply
5 V to the BMI160 chip or Jetson signal pins. Some I2C-only breakouts tie CS high
or do not expose SDO; those need hardware changes before they can use SPI.
Leave INT1 and INT2 unconnected; this example reads the FIFO on a timer.

NVIDIA's [pin definitions](https://github.com/NVIDIA/jetson-gpio/blob/master/lib/python/Jetson/GPIO/gpio_pin_data.py)
identify these signal pins; use the
[carrier board specification](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html#pin-expansion-header)
for electrical details.

## Enable hardware SPI on Jetson

Run on the Jetson:

```sh
sudo /opt/nvidia/jetson-io/jetson-io.py
```

Select the 40-pin header, configure its pins manually, and enable SPI with the
MOSI/MISO/SCK/CS0 pins listed above. Save and reboot. Menu/controller names depend
on the JetPack release. These pins must be assigned to the SPI peripheral.
The application uses Linux `spidev`; it does not toggle GPIO lines in software.

After reboot, inspect the available devices and their controller paths:

```sh
ls -l /dev/spidev*
ls -l /sys/class/spidev/
readlink -f /sys/class/spidev/spidev*/device
```

Match the device's controller and CS index against your Jetson-IO/device-tree
configuration. Header labels and Linux bus numbering can differ. Pass the matching
device path to the application; `/dev/spidev0.0` below is only an example. A missing
node requires fixing the pinmux/device-tree/driver configuration first. Creating
a device file manually does not enable a controller.

See NVIDIA's [Jetson-IO guide](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/HR/ConfiguringTheJetsonExpansionHeaders.html)
and the Linux [spidev interface](https://docs.kernel.org/spi/spidev.html).

## Build and run

On Jetson Linux, install the compiler and CMake if needed:

```sh
sudo apt install build-essential cmake
cmake -S . -B build
cmake --build build
cmake -E chdir build ctest --output-on-failure
./build/bmi160_spi /dev/spidev0.0 100
```

Use `sudo ./build/bmi160_spi /dev/spidev0.0 100` if the device permissions require
it. The optional sample count defaults to 100. CSV samples go to standard output;
diagnostics go to standard error, so samples can be redirected to a file.

To build without CMake:

```sh
cc -std=c11 -Wall -Wextra -Wpedantic -Werror \
  -Ithird_party/BMI160_SensorAPI src/bmi160_spi.c \
  third_party/BMI160_SensorAPI/bmi160.c -lm -o bmi160_spi
```

## Initialization and data

The default configuration is four-wire SPI mode 0, 8-bit words, MSB first, and a
1 MHz bus. Both sensors run at 100 Hz with normal filtering; the ranges are
+/-2 g and +/-2000 degrees/s.

`init_sensor()` waits for power-up, then uses Bosch's `bmi160_init()` to select SPI,
verify CHIP_ID `0xd1`, soft-reset, and select SPI again. It then polls until ACC_CONF
and ACC_RANGE read their reset values `28 03`, reselecting SPI between attempts and
giving up after 50 unsuccessful checks. It configures both sensors
in normal mode through `bmi160_set_sens_conf()`, including the driver's startup
delays, then checks ERR_REG, PMU_STATUS, and configuration readback. Finally it
enables the FIFO in header mode with gyroscope and accelerometer frames
(FIFO_CONFIG_1 `0xd0`), verifies the setting, and flushes the FIFO so the first
frames come from the configured sensors. SPI address and data stay within one
chip-select assertion.

Initialization is needed after power loss or reset because the sensors start in
suspend. This example also resets the device whenever the program starts, so it
must have exclusive ownership. It does not perform offset calibration, self-test,
NVM programming, or orientation estimation. Acceleration includes gravity.

CSV contains signed raw values, acceleration in g, and angular velocity in
degrees/s. Conversion divisors are 16384 LSB/g and 16.4 LSB/(degrees/s), tied to
the configured ranges; update conversions and readback expectations if ranges
change. These values are in the sensor's axes.

This example supports one device per process. A single register transfer is
limited to 1024 bytes, enough to drain a full FIFO; the Linux `spidev` default
buffer is 4096 bytes. Exiting closes `spidev` and leaves the powered sensor running.

### FIFO streaming

The sensor stores each 100 Hz sample as a 13-byte frame (header, gyroscope x/y/z,
accelerometer x/y/z) in its 1024-byte FIFO, which holds about 780 ms of data. Every
50 ms the program reads the FIFO fill level and then the filled bytes in one burst,
parses the frames, and writes one CSV row per gyroscope+accelerometer frame. Because
the sensor buffers between reads, a late wake-up from the Linux scheduler does not
lose samples as long as it is shorter than the FIFO capacity. No interrupt pin is
needed.

The parser also handles control frames:

- A skip frame means the FIFO overflowed: the sensor overwrote the oldest frames
  and reports how many at the start of the next read, up to 255. The program prints
  `FIFO overflowed: N frames lost before sample K`, or `at least 255` when the count
  is saturated, and continues, so rows after that point are no longer one per 10 ms
  of sensor time.
- Frames holding only one sensor are counted and discarded with a warning. They are
  not expected while both sensors run at the same rate.
- Sensortime and input-configuration frames are skipped. Sensortime frames are
  disabled, so CSV rows carry a sample index rather than sensor timestamps; with no
  overflow, row `n` is nominally `n * 10 ms` after the FIFO flush.
- A read can end partway through a frame, for example when a skip frame was
  inserted after the fill level was read. The program keeps the complete frames
  and leaves the partial one, which the sensor delivers again on the next read.
- An unknown header stops the program.

If ten consecutive reads (500 ms) return no complete frame, the program stops with
`No FIFO data for 500 ms`. This catches a stalled or reset sensor and a disconnected
MISO line on a breakout without an SDO pull-up, which reads as an empty FIFO
through the Jetson's pull-down. With a pull-up, the fill level reads as 2047 and
the program stops with `FIFO length 2047 exceeds capacity 1024`.

Register/protocol details: Bosch [BMI160 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi160-ds000.pdf).

## Validation

CTest uses a simulated SPI device through wrapped Linux system calls. It checks
chip identification, reset and SPI reselection, startup waits, waiting for reset
defaults when the sensor settles slowly or never, configuration
readback, FIFO setup, FIFO streaming with a simulated 100 Hz sensor (including
overflow and a stalled FIFO), frame parsing with signed values and control frames,
timeouts, and transport/configuration failures. Run it on Linux or WSL; it does not require an IMU. These checks do not
verify Jetson pinmux, electrical timing, or physical hardware.

## Diagnose chip identification failures

To inspect received chip IDs without resetting or enabling the sensors, run:

```sh
sudo ./build/bmi160_spi /dev/spidev0.0 --probe
```

This mode uses the normal SPI mode 0 and 1 MHz settings, performs the SPI selection
read, and prints ten CHIP_ID reads. It does not write sensor registers. Every read
must return `0xd1` for a successful exit. Transfer failures are reported separately
from unexpected chip IDs. The normal initialization error also includes the last
chip ID retained by the driver; a failed transfer may leave that field at zero.

Repeated `0x00` or `0xff` is a clue to investigate the bus, pin configuration,
power, CS, and MISO connection; neither value alone identifies the cause. Confirm
the module model and pin labels before changing wiring. A valid ID confirms chip
identification but does not verify all sensor configuration or sample acquisition.
With no device driving MISO, pull-downs can produce `0x00` and pull-ups can produce
`0xff`; the actual idle level depends on the carrier, pin configuration, and module.

### Breakout pull-up resistors on the SPI lines

Some "GY-BMI160" breakouts fit 3.9 kOhm (`392`) pull-ups from 3.3 V to SCL, SDA,
CS, and SA0. Check the actual module; board color does not identify its circuit.
On the tested module, removing these four resistors restored Jetson CHIP_ID reads
to `0xd1`, although the unmodified module already worked with an STM32. This
supports a load-dependent interface problem. Auto-direction level shifters can
be sensitive to external pull-ups, but that mechanism has not been confirmed
against the carrier schematic.

To check a breakout for this problem:

- With the module unpowered and disconnected from the Jetson, measure the
  resistance from its 3.3 V pin to SCL, SDA, CS, and SA0. A reading of a few kOhm
  can indicate a pull-up; confirm it against the board traces or schematic.
  Other connected circuits can change the measured resistance, and a powered
  circuit makes the reading invalid.
- Reconnect and power the module, then ground a logic analyzer to the Jetson.
  Capture SCK, MOSI, CS, and MISO at the module during a known transfer. Also check
  for unexpected activity when the bus is idle; a multimeter cannot show pulses.
- Read CHIP_ID from a microcontroller with push-pull GPIO to confirm the module
  itself works.

After confirming excessive pull-up loading, remove the relevant pull-ups for SPI
or design suitable buffering for the carrier. Switching the same physical pins
to GPIO bit-banging does not bypass external circuitry. If the module is later
used over I2C, restore suitable SCL/SDA pull-ups and set CS and SA0 appropriately.

### Trace initialization transfers

To diagnose a failure after chip identification, append `--trace`:

```sh
sudo ./build/bmi160_spi /dev/spidev0.0 1 --trace
```

The trace writes each successful initialization SPI transaction's transmitted and
received bytes to standard error, including the register address byte. It stops
after successful initialization to avoid logging every FIFO read.
It also works with `--probe`. A configuration failure prints the register readback
while retaining the original error result. Trace the first ERR_REG read: the
driver reads it before returning the error and reading the register clears flags.
`-6` is Bosch's accelerometer ODR/bandwidth error, derived from ERR_REG's error
code field. The requested ACC_CONF value `0x28` is the valid 100 Hz normal-filter
setting; this error alone does not establish why the device reported it.

### Register reads immediately after soft reset

`bmi160_set_sens_conf()` reads ACC_CONF and ACC_RANGE, changes only the fields that
differ from the driver's defaults, and writes the result back. The configuration
in this example equals those defaults, so the driver writes back exactly what it
read. An unready read can therefore become an invalid configuration write.

Initialization uses two guards before configuration. The SPI read callback waits
1 ms after every selection read at `0x7f`, including reselection after soft reset.
The 1 ms is empirical, not a datasheet minimum. Then `init_sensor()` polls ACC_CONF
and ACC_RANGE until they read `28 03`, reselecting SPI and waiting 1 ms between
attempts. After 50 unsuccessful checks it returns
`Registers did not reach reset defaults` and `-13`, before writing configuration.
The retry waits total about 50 ms; SPI calls, scheduling, and trace output add
time, so this is an attempt limit rather than a wall-clock deadline. Transport
failures return immediately. The driver also supplies post-write and sensor
power-transition waits.

Trace output changes timing, so success with trace alone does not establish
stable operation. Verify repeated initialization with trace disabled on the
target, including after power cycling.

## Third-party licensing and distribution

Bosch SensorAPI uses BSD-3-Clause. Keep its source headers and complete
[`LICENSE`](third_party/BMI160_SensorAPI/LICENSE). Source and binary distribution
requirements and the pinned upstream revision are recorded in
[`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). The upstream repository is
archived; dependency updates require deliberate review.

For binary packaging, `cmake --install build --prefix <destination>` installs the
executable, Bosch license, and third-party notices together. If packaging the
executable by another method, include the license and notices with the delivered
materials. Keep those files in container/device firmware distribution packages too.
This third-party license does not choose a license for the project's own code.
