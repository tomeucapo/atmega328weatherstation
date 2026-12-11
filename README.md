# Meteonexus Weather Station

Firmware and KiCad designs for an ATmega328P weather station and its battery-powered LoRa sensor nodes. The master reads local wind, rain and temperature sensors, displays measurements on an OLED, stores records in I²C EEPROM, and receives remote BME280 readings over LoRa.

The original trainer board includes an optocoupled input for pulse sensors, including 24 V anemometers, and an FT232 USB-to-serial interface.

<p align="center">
  <img src="images/all_system.jpg" alt="Complete ATmega328P weather station system running" width="700">
</p>

| Mounted base station | LoRa remote node |
| --- | --- |
| <img src="images/base_station.jpeg" alt="Base station" width="400"> | <img src="images/remote_node.jpeg" alt="LoRa remote node" width="400"> |

| Main board | I2C I/O Expansion board |
| --- | --- |
| <img src="images/board.jpg" alt="ATmega328P weather station board" width="400"> | <img src="images/io_expansion.jpg" alt="IO Expansion board" width="400"> |

[PCB project page](https://www.pcbway.com/project/shareproject/Anemometer_with_ATMega128P_fbefd825.html) · [Master schematic (PDF)](schematic/anemometre.pdf) · [IOExtension schematic (PDF)](schematic/IOExtension/IOExtension/IOExtension.pdf) · [Local LoRa/BME280 schematic (PDF)](schematic/lora_bme280_local/lora_bme280_local/lora_bme280_local.pdf) · [Remote LoRa/BME280 schematic (PDF)](schematic/lora_bme280_remote/lora_bme280_remote.pdf)

<p align="center">
  Thanks to<br>
  <a href="https://www.pcbway.com/project/shareproject/Anemometer_with_ATMega128P_fbefd825.html">
    <img src="https://pcbwayfile.s3.us-west-2.amazonaws.com/web/250220/PCBWayBadgeContestLOGOdownload.svg" alt="PCBWay — view the PCB project" width="240">
  </a>
</p>

## Features

- Wind speed from an anemometer and rainfall counting.
- Local temperature from a DS18B20 and indoor temperature, humidity and pressure from a BME280.
- SSD1306 OLED with text, temperature-graph, and weather-icon forecast views.
- MCP23017 I/O expander, including an external LED and view button.
- I²C EEPROM logging and weather forecast calculations.
- SX1276/78 LoRa support for up to two remote BME280 nodes.
- Separate firmware target for the low-power remote node.
- Optional BME280 and LoRa devices are detected at startup; if the LoRa module is absent, the master reports it over UART and continues with local functions.

## Hardware

### Master board

| ATmega328P pin | Function |
| --- | --- |
| PB0 | Anemometer input capture (ICP1) |
| PB1 | Rain gauge input (PCINT1) |
| PB2 | DS18B20 1-Wire data; use a 4.7 kΩ pull-up |
| PB3/PB4/PB5 | SPI MOSI/MISO/SCK for the LoRa module |
| PC4/PC5 | I²C SDA/SCL, 100 kHz |
| PD0/PD1 | UART RX/TX, shared with the onboard FT232 |
| PD3/PD4/PD5 | LoRa DIO0 / RESET / CS (NSS) |
| PD6 | Status LED |

The I²C bus is shared by the MCP23017 (`0x20`), SSD1306 (`0x3C`), EEPROM (`0x54`) and BME280 (`0x76`). PB2 is also the ATmega328P SPI `SS` pin, so the firmware suspends SPI while it communicates with the DS18B20 and restores SPI master mode afterward.

The master MCU operates at 8 MHz. The RFM95W/Ra-02 LoRa module is a **3.3 V device**; use a suitable 3.3 V regulator and level shifting between it and a 5 V MCU. Keep the module's chip-select pulled high so ISP programming does not select the radio.

### LoRa remote node

The remote uses an ATmega328P at 3.3 V / 8 MHz, a BME280 and an SX127x radio. It transmits approximately every 64 seconds and sleeps between transmissions. The master marks a node offline after 180 seconds without a packet.

The node ID (`1`–`8`) is selected at startup via a 3-bit DIP switch or jumpers on `PD5` (bit 0), `PD6` (bit 1) and `PD7` (bit 2) connected to `GND`:

- All switches open (`000`) → **Node 1**
- `PD5` closed to `GND` (`001`) → **Node 2** (32 s initial TX offset)
- `PD6` closed to `GND` (`010`) → **Node 3** (16 s initial TX offset)
- Up to `PD5`+`PD6`+`PD7` closed (`111`) → **Node 8**

No external pull-up resistors are required: the firmware briefly enables the ATmega328P internal pull-ups at boot to read `PD5`–`PD7`, then disables the pull-ups on any closed (`GND`) inputs so they draw 0 µA during power-down sleep.

For remote battery measurement, use a divider VIN—330 kΩ—PC0/ADC0—10 kΩ—GND and 100 nF from PC0 to GND. This keeps PC0 below AVCC for VIN up to 6 V. The firmware resistor constants must match this wiring. Calibrate the ADC reference for best accuracy.

## Build

Install CMake and the AVR toolchain (`gcc-avr`, `avr-libc`; `binutils-avr` may be a separate package on your system). The master and remote are separate CMake projects.

### Master firmware

From the repository root:

```sh
cmake -S src -B src/build
cmake --build src/build
```

The build creates `src/build/firmware.elf` and `src/build/firmware.hex`. If CMake cached a host compiler instead of `avr-gcc`, use a fresh build directory and configure again.

### LoRa remote firmware

```sh
cmake -S src/lora_remote -B src/lora_remote/build
cmake --build src/lora_remote/build
```

A single firmware image supports all remote nodes when using the `PD5`–`PD7` DIP switch / jumpers. If the hardware does not have the DIP switch populated, you can still set the base node ID at compile time in a separate build directory:

```sh
cmake -S src/lora_remote -B src/lora_remote/build_node2 -DLORA_NODE_ID=2
cmake --build src/lora_remote/build_node2
```

The remote's optional UART diagnostics are disabled by default. Enable them with `-DLORA_DEBUG_UART=ON` in a separate build directory; output is 9600 baud, 8N1, on PD1/TXD and uses 3.3 V logic levels.

```sh
cmake -S src/lora_remote -B src/lora_remote/build_debug -DLORA_DEBUG_UART=ON
cmake --build src/lora_remote/build_debug
```

The remote build creates `firmware_remote.elf` and `firmware_remote.hex` in its selected build directory. For UART diagnostics, connect a 3.3 V USB-to-serial adapter's RX to PD1/TXD and connect GND; the remote only transmits debug output.

Both projects provide a `flash` target that invokes `avrdude` with the `dragon_isp` programmer. Select the appropriate build directory and connect the programmer before running it:

```sh
cmake --build src/build --target flash
cmake --build src/lora_remote/build --target flash
```

## Master serial interface

The master UART is 9600 baud, 8N1 on PD0/PD1, exposed through the onboard FT232. It provides an interactive prompt (`> `) with character echo; commands are terminated by CR or LF.

| Command | Purpose | Typical response |
| --- | --- | --- |
| `HELP` | List available serial commands | Command summary |
| `GET LOCAL WIND` | Read wind speed | `WIND SPEED=<v> km/h` |
| `GET LOCAL RAIN` | Read rain-tip count, total rainfall and rain rate | `RAIN_COUNT=...`, `RAIN_MM=...`, `RAIN_RATE=... mm/h` |
| `GET LOCAL DS18B20` | Read the exterior DS18B20 temperature | `TEMP=<v> C` or `TEMP_ERR` |
| `GET LOCAL BME` | Read indoor BME280 data and calculated dew point | `BME_TEMP=...`, `BME_HUM=...`, `BME_PRESS=...`, `DEWPOINT=...` (or `BME280_NOT_FOUND`) |
| `GET LOCAL FORECAST` | Print the current weather forecast | `PRED: ...` |
| `GET REMOTE 1 BME`, `GET REMOTE 2 BME` | Read the selected remote LoRa node status | `EXT<n>_LINK=OK/NO`, `EXT<n>_AGE=...`, `EXT<n>_TEMP=...`, `EXT<n>_HUM=...`, `EXT<n>_PRESS=...`, `EXT<n>_BATTERY=...`, `EXT<n>_SEQ=...`, `EXT_BAD=...` |
| `RESET RAIN` | Reset the rain-tip counter | `RAIN RESET OK` |
| `DUMP` | Dump logged EEPROM records in chronological order | `LOG_COUNT=...`, `LOG <HH:MM:SS> ...`, `LOG_END` |
| `VIEW` | Cycle OLED view (`TEXT` → `BME` → `EXT1` → `GRAPH` → `FORECAST`) | `VIEW=TEXT`, `VIEW=BME`, `VIEW=EXT1`, `VIEW=GRAPH`, or `VIEW=FORECAST` |
| `SET MCP ON <pin>`, `SET MCP OFF <pin>` | Set an MCP23017 output; use `0`–`6`, `A0`–`A6` or `B0`–`B7` (port A is the default; `A7` is reserved for the button) | `MCP_ON=A0` / `MCP_OFF=B3` |
| `LORA INIT [DETAIL]` | Re-initialize the local SX127x radio (optionally printing SPI/modem registers) | `LORA_INIT_STATUS=OK/FAIL`, `SX127X_VERSION=0x...` |
| `LORA PROBE` | Read the SX127x `RegVersion` register (`0x42`) | `LORA_PROBE_VERSION=0x... STATUS=OK/FAIL` |

Unrecognized commands or invalid arguments reply with `ERR`.

The OLED cycles through five views (via the `VIEW` command or the button on MCP23017 `GPA7`): main local summary (wind, rain rate, exterior DS18B20 and indoor BME280 temperatures, run time), local BME280 node (`TEMP`, `HUM`, `PRES`), remote node 1 telemetry, a 64-sample temperature history graph, and the weather forecast screen with status icons. `src/test.py` is an older host-side script and still uses legacy `@STAT_*` command names.

## Repository layout

- `src/weatherstation/` — master firmware (scheduler, tasks, serial CLI, OLED display, 1-Wire/DS18B20, MCP23017, EEPROM datalogger and forecast).
- `src/common/` — shared drivers used by both master and remote (TWI/I²C, SPI, BME280, SX127x and LoRa frame protocol).
- `src/lora_remote/` — battery-powered remote-node firmware.
- `schematic/` — KiCad schematics and PCB designs for the master and LoRa nodes.
