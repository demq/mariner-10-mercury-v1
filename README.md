# Mercury V1 engineering project

Save agent notes and handovers in `agents_docs/` with a `yyyy-mm-dd_` filename prefix. [Session handover for 5 December 2026](agents_docs/2026-12-05_HANDOVER.md)

## Development environment

Initial inspection on 5 December 2026.

| Component | Observed |
| --- | --- |
| Host | Apple silicon (`arm64`), macOS `27.2.1` (`26B131`) |
| Default Python | Homebrew Python `3.15.0` with pip `26.2.1` |
| Other Python installations | Homebrew `3.14.7` and Apple `3.9.6` |
| Package and environment tools | Homebrew `7.0.12` and `uv 0.12.19` |
| Version control | Git `2.55.0` installed, workspace has no Git repository yet |
| Apple developer tools | Xcode Command Line Tools at `/Library/Developer/CommandLineTools` |
| Espressif tools | `esptool` and `espefuse` `5.7.0` installed in `.venv` |

`uv` manages the project’s Python environment. `.python-version` pins Python `3.14.7`, `pyproject.toml` declares the dependencies, and `uv.lock` records their resolved versions. Keep those three files in version control. The generated `.venv/` is ignored by Git. [uv project sync documentation](https://docs.astral.sh/uv/concepts/projects/sync/)

From the project directory, run `uv sync --locked` for initial setup or after the lockfile changes. Activate the environment once per shell session.

```sh
uv sync --locked
source .venv/bin/activate
```

### Before pushing from a new clone

Install [Gitleaks](https://github.com/gitleaks/gitleaks) and point Git at the project's hooks. On macOS with Homebrew:

```sh
brew install gitleaks
git config --local core.hooksPath .githooks
```

The push hook checks commit history and messages for credentials and rejects committed paths covered by the repository's ignore rules. Keep credentials in your local environment or ignored local config files.

## USB device

macOS’s I/O Registry associates both serial nodes below with the same Espressif USB device. The descriptors match the ESP32-C6’s built-in USB Serial/JTAG interface. JTAG debugging access remains untested. [Espressif’s ESP32-C6 JTAG guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-guides/jtag-debugging/index.html)

| Property | Observed |
| --- | --- |
| USB vendor | Espressif (`0x303a`) |
| USB product | USB JTAG/serial debug unit (`0x1001`) |
| USB location | `0x08310000` |
| Serial callout device | `/dev/cu.usbmodem83101` |
| Serial dial-in device | `/dev/tty.usbmodem83101` |

`lsof` listed no processes holding either serial node during the initial inspection. To repeat macOS enumeration, use `ioreg -p IOUSB -w 0` for USB devices and `ioreg -r -c IOSerialBSDClient -l -w 0` for the serial nodes.

## Starting hardware record

The project’s starting record identifies a Rocketry Ltd Mercury V1 with an ESP32-C6, board revision 3, and factory firmware `2.50`. It reports `1028 KB` of internal storage, a `MercuryAlt_5039` Wi-Fi access point at `http://192.168.0.1`, and UART streaming through the GP pads. It also records working factory serial communication, access to settings and flight logs, and zero recorded flights. [Mercury V1 manufacturer manual](https://www.altimetercloud.com/support/mercuryv1/)

## Chip, flash, and security

The ROM bootloader identified an `ESP32-C6FH4` in a QFN32 package, silicon revision `v0.2`, with a 40 MHz crystal. `esptool flash-id` read JEDEC ID `46 40 16` and detected 4 MiB (4,194,304 bytes) of embedded SPI flash. The factory UI reports `1028 KB` of storage. [Espressif flash ID documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/basic-commands.html#read-spi-flash-id-flash-id)

`esptool get-security-info` reported Secure Boot disabled, flash encryption disabled, ROM security flags `0x00000000`, and `SPI_BOOT_CRYPT_CNT` of `0x0`. The ROM accepted USB download-mode commands. The project keeps flash and eFuses read-only. [Espressif security information documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/advanced-commands.html#read-security-info-get-security-info)

## Verified factory flash backup

On 5 December 2026, `esptool 5.7.0` read the entire flash range, `0x000000` through `0x3FFFFF`, twice using Espressif’s RAM-resident stub. Both reads were exactly 4,194,304 bytes and matched byte for byte. `esptool image-info` also validated the bootloader image checksum and embedded SHA-256 hash. After the second read, esptool issued a hard reset. The factory firmware version in the filename comes from the starting hardware record. [Espressif flash read documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/basic-commands.html#read-flash-contents-read-flash)

- Image `backups/mercury-v1-rev3-factory-2.50-2026-12-05.bin`
- SHA-256 `563d85754457a6db9e0e255d361547f84e48eb2b66a809344b3e9fc36e48921f`

The image and checksum are owner-readable local files. The `backups/` directory is excluded from Git because a full device image can include Wi-Fi settings and other device-specific data. To verify the saved file, run the following from the project directory.

```sh
cd backups
shasum -a 256 -c mercury-v1-rev3-factory-2.50-2026-12-05.bin.sha256
```

### Recovery options

The saved image is the rollback copy for this board. It contains the bootloader, partition table, factory app, and all flash-backed data at capture time. An offline check validated the partition table checksum at `0x8000` and the factory app checksum and hash at `0x10000`. The factory app partition is 2,088,960 bytes. [Espressif partition table documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-guides/partition-tables.html)

A full rollback would restore the image to the same board over the USB ROM connection, verify the flash contents against the backup before booting, and then confirm factory startup and settings. The ROM connection worked during capture, and no physical restore has been performed. eFuses are outside the flash image and must stay untouched. [Espressif write documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/basic-commands.html) · [Espressif verification documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/advanced-commands.html#verify-flash-data-verify-flash)

The manufacturer also offers a USB firmware updater with an app update option and a full factory installation option. Use the saved image when the exact captured firmware and flash-backed settings are required. [Mercury V1 recovery manual](https://www.altimetercloud.com/support/mercuryv1/restoring-original-code/)

## Bench telemetry over USB

MercuryBench was installed on 5 December 2026 in the factory application partition at `0x10000`. The pre-install read matched the saved factory image exactly. A full post-install read matched the compiled app and found all flash differences inside `0x010000`–`0x059FFF`. The original bootloader, partition table, and flash-backed settings and data matched the pre-install image byte for byte. The factory app provides the original Wi-Fi and logging features when restored.

The [MercuryBench sketch](firmware/MercuryBench/MercuryBench.ino) streams live sensor data through the existing USB-C cable. The manufacturer documents a telemetry stream on the GP UART pads and flight summaries on the built-in USB serial port for units running factory firmware `2.50`. [Factory USB serial manual](https://www.altimetercloud.com/support/mercuryv1/summary-via-usb/) · [Factory UART setting](https://www.altimetercloud.com/support/mercuryv1/via-the-altimeter-cloud/#uart)

MercuryBench targets board revision 3. It enables the sensor rail on GPIO 20 and uses I²C on GPIO 21 and 22. It reads the Bosch BMP581 at `0x47` and ST LSM6DSO32 at `0x6b`. With USB power present, it emits newline-delimited JSON at approximately 10 Hz. It uses sensor axes directly and configures the IMU for ±4 g and ±250 °/s. The sketch supports a manual USB bench test on GP6. [Mercury pressure sensor example](https://www.altimetercloud.com/support/mercuryv1/code-pressure-sensor/) · [Mercury IMU example](https://www.altimetercloud.com/support/mercuryv1/code-accelerometer-gyro/) · [ST datasheet](https://www.st.com/resource/en/datasheet/lsm6dso32.pdf)

The stream includes pressure in hPa, barometer temperature in °C, relative altitude in metres, acceleration in g, and angular rate in °/s. The IMU readings are raw and can have an offset at rest. Altitude is referenced to the first 20 valid pressure samples after USB power is detected. Hold the board still for this baseline. A `null` indicates a sample or baseline is unavailable. The pressure altitude is an estimate and can drift with ambient pressure.

### Build on the Mac

The project-local `.arduino/` toolchain includes Arduino CLI `1.6.0`, ESP32 Arduino core `3.3.12`, and Adafruit BMP5xx Library `1.0.3`. The following command builds the sketch from the project directory and produces `.arduino/build/MercuryBench.ino.bin`. [Arduino CLI installation](https://docs.arduino.cc/arduino-cli/installation) · [Espressif core release](https://github.com/espressif/arduino-esp32/releases/tag/3.3.12)

```sh
export ARDUINO_DIRECTORIES_DATA="$PWD/.arduino/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$PWD/.arduino/downloads"
export ARDUINO_DIRECTORIES_USER="$PWD/.arduino/user"
export ARDUINO_BUILD_CACHE_PATH="$PWD/.arduino/cache"
.arduino/bin/arduino-cli compile \
  --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=4M,FlashMode=dio,FlashFreq=80 \
  --build-property 'compiler.cpp.extra_flags=-DMERCURY_BENCH_PRESERVE_NVS' \
  --build-property 'compiler.c.elf.extra_flags=-Wl,--wrap=nvs_flash_init' \
  --build-path .arduino/build firmware/MercuryBench
```

The linker wrap bypasses Arduino's automatic NVS initialization during startup. MercuryBench uses sensor readings and RAM state only, so it can run without opening the factory settings partition.

### Test at home

The 16-second synthetic profile exercises the telemetry format with a rise, descent, and return to the starting altitude. The records identify the source as `simulation`, and the tool uses only the Mac in this mode.

```sh
python tools/telemetry.py --simulate
```

Use the command below for a live test with MercuryBench running. Keep the board on the bench with external outputs disconnected. At rest, the acceleration magnitude should be around 1 g and the gyro should read near zero. Tilt the board gently to check the acceleration axes. Move it slowly from one level to another to check that relative altitude moves in the expected direction. These are sensor and data-path checks. Flight behaviour and flight readiness require separate validation.

```sh
python tools/telemetry.py --port /dev/cu.usbmodem83101
```

Local verification covered the ESP32-C6 build and image checksums, the full synthetic profile, and the Python serial reader against a macOS pseudo-terminal.

Hardware verification captured 45 USB frames at 9.91 Hz. Each frame contained pressure, barometer temperature, acceleration, and angular rate. Relative altitude appeared after the 20-sample baseline. The median acceleration magnitude was 0.9855 g and the raw gyro magnitude was 3.06 °/s. Live data resumed after the flash readback reset.

## Local web dashboard

From the project directory, activate `.venv` and start the dashboard.

```sh
source .venv/bin/activate
python tools/dashboard.py --port /dev/cu.usbmodem83101
```

Open [the local dashboard](http://127.0.0.1:8765) and select **Start stream**. **Finish stream** closes the Mac's serial connection and leaves recent measurements on screen. Close any serial terminal or telemetry CLI already using the port before starting. The server listens on localhost and uses the existing project dependencies. For a hardware-free test, run `python tools/dashboard.py --simulate`.

The bench charts default to 20 seconds and automatic Y limits. Open **Axis ranges** on any chart to set the rolling time window (1–600 seconds), enter Y limits, or zoom in and out vertically. **Reset axes** restores the defaults for that chart. Longer windows fill as the browser receives samples. The charts show relative altitude, absolute pressure in hPa, signed rotation rate around gravity-aligned vertical, and signed acceleration along the board's X, Y, and Z axes. The acceleration traces share a chart with fixed +1 g and −1 g reference lines and use the same colors as the 3D board arrows. Acceleration includes gravity. The separate gyroscope readout shows the native sensor axes. Select **Maximize** on any chart or the orientation view. **Restore** or Escape returns the panel to the dashboard.

In the orientation panel, X runs side-to-side, Y points forward away from the model's USB end, and Z points out of the board's top. The default maps board X to sensor −Y, board Y to sensor −X, and board Z to sensor −Z. Adjust **Board forward** and **Board top** to match the actual mounting of the sensor or board. **Gravity** keeps the reference Z vertical. **Set start pose** makes the current orientation the zero point for the **Start pose** frame. Pitch is about board X and roll is about board Y in this convention. The LSM6DSO32 supplies acceleration and angular rate, so the dashboard estimates yaw relative to the stream or captured pose. Yaw can drift without an external heading reference. [LSM6DSO32 datasheet](https://www.st.com/resource/en/datasheet/lsm6dso32.pdf)

**Zero altitude here** sets a fixed display reference. For stationary USB tests, enable **Track bench zero** to zero the display and let the reference follow slow pressure changes with a five-second time constant. Switch it off before moving the board to hold the last reference. The air-pressure readout and recorded sensor data retain the raw measurements. At the start of a stream, the dashboard looks for 20 steady samples to estimate the gyro offset once. The board can rest at an angle. **Zero gyro at rest** repeats the measurement if the offset changes. Angular speed is in degrees per second. Drag the 3D view or use the arrow keys to orbit. Board mounting and zero controls affect the browser display.

### Flight sessions

The dashboard opens on **Sensors**. Use **Flight trajectory** for capture, simulation, and replay. Start the USB stream and keep the board still for about a second to initialise the reference. **Start capture** stays available as you move the board. It establishes the current elevation as ground level. Once the rocket rises at least 0.15 m, a descent back through ground level ends and saves the session automatically. **Stop & save** can end the session earlier. Both tabs share the same stream.

Choose a **Saved session** to scrub or replay it. The rocket's nose follows **Board forward** and its orientation follows the recorded gyroscope. **Export JSON** includes the original samples, mounting calibration, estimated position, velocity, and orientation. When available, the final sample includes the interpolated touchdown time. **Simulate flight** replays a synthetic flight through touchdown without a USB stream.

The plot starts at zero position and velocity. The gyroscope tracks orientation so the plot can rotate the accelerometer readings into a common frame and remove gravity. A jolt changes velocity. In a live capture, when the remaining acceleration falls below 0.04 g, the plot keeps the last velocity so the rocket coasts. It also coasts through missing IMU intervals and flags those intervals and readings near the sensor limits. This is a relative estimate that can drift, especially in longer captures. The barometer still appears in the live altitude chart.

## Parachute servo bench test

The water-rocket handover specifies a GH-S43D servo and a candidate FB 652030 1S LiPo supply on the external side of the J1 connector. J1 is designed to carry a GP6 control signal and common ground. The handover leaves servo connector mapping, battery polarity, and power compatibility open. Start the physical validation with the unloaded linkage and the bottle unpressurised after the electrical checks pass. [Electronics handover](../electronics/HANDOVER.md) · [Wiring overview](../electronics/hatch-wiring.svg)

In **Sensors → Bench servo**, choose a target with the slider or use **Step left**, **Centre**, or **Step right**. Each step is 10% of the range from centre to one end. Both sliders show nominal angle from centre and pulse width. Select a degree mark for a quarter-travel preset (−45°, −22.5°, 0°, +22.5°, +45°). Use **Reverse direction** if the horn moves opposite to the direction shown. **Set pulse width directly** accepts 1000–2000 µs in 1 µs increments. Adjusting any of these controls only selects a target. Select **Move to target** to send it.

**Live position** sends as you drag. Tap **Move left** or **Move right** for one step, or hold a button to repeat. Both controls use the same direction setting. The board updates the 50 Hz signal with each live command and releases GP6 750 ms after the last update.

The controls become available when the board advertises GP6 support over USB. The updated sketch sends the selected pulse at 50 Hz for 750 ms and then releases GP6. A board reply confirms completion of the PWM test. Watch the horn to verify physical movement. The servo command requires the GP6 bench firmware.

| Connection | Servo use |
| --- | --- |
| Front GP6 and GND holes | Solder a pair of leads or a correctly spaced header. For the existing harness, solder the GP6 and GND pigtail once and use the J1 plug to remove the board. Loose jumper pins can shift and lose contact. |
| White four-pin side connector beside USB-C | The 3.3 V I²C expansion port carries SDA, SCL, 3V3, and GND. A separately powered PCA9685 board can generate servo PWM here with firmware support. This bench test uses GP6. |
| Small front connector marked RXP | Carries the GP signals and I²C through a matching expansion board. The general manual describes ten pins, while the Rev 3 schematic names a six-contact Molex 505066-0622 receptacle. Confirm the fitted part, the mating board and the pinout for this revision before using it. |

Power the servo from a qualified separate supply and share ground with the Mercury. GP6 carries 3.3 V PWM. The GH-S43D supply range under load, connector polarity, peak current, and input compatibility remain to be checked for this harness. [Mercury expansion ports](https://www.altimetercloud.com/support/mercuryv1/outputs/) · [Rev 3 schematic](https://www.altimetercloud.com/c/cloud_techfiles.cgi?id=2) · [Molex connector specifications](https://www.molex.com/en-us/products/part-detail/5050660622)
