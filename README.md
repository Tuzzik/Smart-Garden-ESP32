[README.md](https://github.com/user-attachments/files/36974124/README.md)
# Smart Garden

**Firmware version:** 1.0

Smart Garden is an ESP32-based prototype for growing three plants with automated irrigation and height-adjustable LED lighting. It was developed as part of a thesis project at Tallinn University of Technology (TalTech), Virumaa College.

The system monitors soil moisture, air temperature, air humidity and the distance between the grow light and the growing area. An integrated display and rotary encoder provide local monitoring and configuration without a network connection.

## Features

- Independent soil moisture monitoring for three growing zones.
- Sequential irrigation using one water pump and three normally closed solenoid valves.
- Configurable LED lighting schedule.
- Automatic upward adjustment of the grow light and supervised manual lowering.
- Temperature and relative humidity measurements.
- 240 × 240 colour TFT interface with a rotary encoder and buttons.
- Non-volatile storage of irrigation and lighting settings.
- Explicit system activation after every restart.

## Hardware

| Component | Purpose |
| --- | --- |
| ESP32 development board | Main controller |
| ST7789 TFT, 1.3", 240 × 240, SPI (GMT130-V1.0) | Local display |
| Rotary encoder with push button and separate K0 button | User input |
| 3 analog soil moisture sensors | Independent soil monitoring |
| AHT20 | Air temperature and humidity |
| Ultrasonic distance sensor | Grow light distance measurement |
| 28BYJ-48 stepper motor and ULN2003 driver | Height adjustment |
| Normally closed upper limit switch | Upper travel limit |
| Water pump and 3 normally closed solenoid valves | Irrigation |
| LED grow light | Plant illumination |
| MOSFET driver module and suitable DC power supplies | Actuator switching and power |

### ESP32 pin assignments

These assignments correspond to the firmware in [Smart_Garden.ino](Smart_Garden.ino). GPIO numbers refer to the classic ESP32, not physical header pin numbers.

| Component / signal | GPIO |
| --- | --- |
| TFT SCK | 23 |
| TFT SDA / MOSI | 22 |
| TFT RES | 18 |
| TFT DC | 19 |
| TFT CS | Not used |
| Soil sensor — Plant 1 | 35 |
| Soil sensor — Plant 2 | 39 |
| Soil sensor — Plant 3 | 34 |
| AHT20 SDA | 16 |
| AHT20 SCL | 17 |
| Ultrasonic TRIG | 4 |
| Ultrasonic ECHO | 36 |
| Encoder A | 25 |
| Encoder B | 26 |
| Encoder push | 27 |
| K0 / back button | 3 (RX0) |
| Upper limit switch | 21 |
| LED driver input | 2 |
| Pump driver input | 12 |
| Valve driver — Plant 1 | 0 |
| Valve driver — Plant 2 | 32 |
| Valve driver — Plant 3 | 33 |
| Stepper driver | 15, 14, 13, 5 (AccelStepper constructor order) |

The ST7789 module in the prototype is powered at 3.3 V. Its BLK pin is left unconnected because the backlight operates by default on this specific module. The firmware uses hardware SPI, mode 3, at 16 MHz, with rotation set to 3.

The upper limit switch is configured as a normally closed contact to ground with an internal pull-up. An open contact stops upward movement.

**Wiring notes:** Use a common reference ground for the non-isolated DC control circuits, suitable drivers for the loads and 3.3 V-compatible signals at the ESP32. Use a level shifter or a correctly designed divider for a 5 V ultrasonic ECHO signal. Never connect a pump, solenoid or motor directly to a GPIO. Verify UART isolation for K0 on RX0; the USB-UART transmitter must not be shorted by the button. GPIO0, GPIO2, GPIO5, GPIO12 and GPIO15 also affect boot configuration, so the attached circuits must preserve valid startup levels.

## Software requirements

- [Arduino IDE](https://www.arduino.cc/en/software)
- [Arduino core for ESP32](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) by Espressif Systems
- AccelStepper
- Adafruit GFX Library
- Adafruit ST7735 and ST7789 Library
- Adafruit AHTX0
- Adafruit BusIO and Adafruit Unified Sensor (dependencies, if not installed automatically)

SPI, Wire and Preferences are provided by the ESP32 Arduino core.

## Installation

1. Download or clone this repository into a folder named `Smart_Garden`.
2. Open `Smart_Garden.ino` in Arduino IDE.
3. Install ESP32 board support and the required libraries using Boards Manager and Library Manager.
4. Select the corresponding ESP32 board (ESP32 Dev Module for the prototype) and serial port.
5. Disconnect actuator power and verify the wiring before uploading the sketch.
6. Compile and upload the firmware. Allow the startup sequence to finish.
7. Check the sensor readings, calibrate the soil sensors if required, and configure the date, time and lighting schedule.
8. With the installation safely supervised, restore actuator power and hold K0 for about one second to enable the system.

The serial monitor can be used at **115200 baud** for diagnostic readings.

## User interface

| Screen | Function |
| --- | --- |
| Home | Date and time, temperature, air humidity, soil moisture and output status |
| Soil | Individual moisture readings and progress bars |
| Watering | Irrigation status for each growing zone and the pump |
| Lighting | LED status, current distance, target distance and height control status |
| Settings | Moisture target, distance, lighting duration, mode, clock and lighting start/end |

### Controls

- **Rotate the encoder:** switch screens or change a selected setting.
- **Press the encoder in Settings:** enter selection mode, edit a value and confirm changes. For date and time, press to advance between fields.
- **Short press K0:** return to the previous settings level or the Home screen.
- **Hold K0 for about 1 second:** enable or disable actuator control.
- **Hold the encoder for 10 seconds on the Lighting screen:** lower the light manually. Keep the button pressed while supervising the movement. Each lowering operation is limited to 2 seconds and stops if the button is released; release and repeat if further movement is required.

The display and sensors remain available while actuator control is disabled. Manual mode disables automatic irrigation; it does not disable the lighting schedule or automatic upward adjustment.

## Control logic

### Irrigation

The firmware compares each valid soil moisture reading with the configured target. If several plants need water, they are served sequentially using a round-robin selection.

For each selected zone:

1. Open the corresponding solenoid valve.
2. Wait approximately 200 ms, then start the pump.
3. Run the pump for a nominal 3 seconds.
4. Stop the pump and wait approximately 200 ms before closing the valve.
5. Wait at least 120 seconds before another irrigation cycle for that same zone.

A zone is limited to three irrigation cycles until its measured moisture reaches the target. Invalid sensor readings prevent a new cycle for the corresponding zone. The firmware controls irrigation duration; it does not measure the actual volume of water delivered.

### Lighting

The LED is switched on according to the configured start time and daily lighting duration. Both date and time must be confirmed after a restart before the lighting schedule becomes active.

### Height adjustment

The ultrasonic sensor uses a five-sample median filter. If valid measurements remain below the configured target minus 1 cm for approximately 10 seconds, the stepper motor raises the grow light.

Each upward movement stops on reaching the distance threshold, the upper limit switch, 150 motor steps, a 2-second movement timeout or loss of valid distance data. After movement, the mechanism settles for 2 seconds before measurements are collected again.

Downward movement is manual and does not use distance measurements or a lower limit switch.

## Default settings

| Setting | Default | Configurable range |
| --- | --- | --- |
| Soil moisture target | 50% | 0–100% |
| Grow light distance | 11 cm | 5–30 cm |
| Daily lighting duration | 14 h | 1–24 h |
| Lighting start time | 07:00 | 00:00–23:59 |
| Irrigation mode | Auto | Auto / Manual |

Stored settings are restored from ESP32 non-volatile memory. Date and time are maintained by the ESP32 system clock while running and must be configured again after a restart. No external real-time clock or network time synchronisation is implemented.

The initial soil sensor calibration uses raw ADC values of 2700 (dry) and 1500 (wet). These values are prototype-specific and should be adjusted for the actual sensors and growing medium.

## Prototype limitations and safety

This is an academic prototype, not a certified or fail-safe unattended irrigation product.

- The mechanism has no lower limit switch. Manual lowering requires continuous supervision.
- Water volume, flow and reservoir level are not monitored; protect the pump from dry running and check for leaks.
- Software timing and output shutdown do not replace hardware protection. Boot-time GPIO states can differ from their configured runtime states.
- Keep water away from electrical connections; use appropriate low-voltage supplies, driver protection and secure wiring.
- Disconnect actuator power before maintenance, wiring changes or firmware uploads. Use a physical power disconnect in an unsafe situation.
- Confirm safe motor direction, upper-limit operation and output behaviour before enabling the assembled system.

ESP32 hardware reference: [GPIO documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html).

## Repository contents

- `Smart_Garden.ino` — ESP32 firmware, including the user interface and control algorithms.
- `README.md` — project documentation, hardware configuration and operating instructions.
