# STM32F103C8T6 Health Monitor

A multi-sensor health monitoring system based on the STM32F103C8T6 (BluePill) microcontroller, featuring real-time OLED display with multi-page UI and Bluetooth data transmission.

## Hardware

| Component  | Protocol | Pins                        | Description                  |
|------------|----------|-----------------------------|------------------------------|
| STM32F103C8T6 | -     | -                           | ARM Cortex-M3 @ 72MHz       |
| SSD1306 OLED  | I2C1  | PB6=SCL, PB7=SDA            | 0.96" 128x64 monochrome     |
| MPU6050       | I2C1  | PB6=SCL, PB7=SDA (shared)   | 6-axis IMU (Accel + Gyro)   |
| MAX30102      | I2C1  | PB6=SCL, PB7=SDA (shared)   | Heart rate + SpO2 sensor    |
| HC-05         | USART1| PA9=TX, PA10=RX             | Bluetooth 9600 8N1          |
| KEY1          | GPIO  | PA4 (pull-up, active-low)   | Next page                   |
| KEY2          | GPIO  | PA5 (pull-up, active-low)   | Previous page               |
| KEY3          | GPIO  | PB4 (pull-up, active-low)   | Manual Bluetooth send       |
| KEY4          | GPIO  | PB5 (pull-up, active-low)   | Toggle auto-send            |
| ST-Link       | SWD   | SWDIO, SWCLK, GND, 3.3V    | Programming & debug         |

### I2C Bus Addresses

| Device   | 7-bit Address | 8-bit (Write) |
|----------|---------------|---------------|
| SSD1306  | 0x3C          | 0x78          |
| MPU6050  | 0x68          | 0xD0          |
| MAX30102 | 0x57          | 0xAE          |

## Features

- **OLED Multi-page UI** with key navigation
  - Page 0: Heart Rate & SpO2 display (MAX30102)
  - Page 1: IMU attitude display - Pitch, Roll, Accel, Gyro (MPU6050)
  - Page 2: All sensor data summary
  - Status bar with page indicator and Bluetooth connection status

- **MPU6050 IMU Driver** with Kalman filter angle estimation
  - Sensor fusion: accelerometer + gyroscope
  - 1-D Kalman filter per axis (pitch & roll)
  - Configurable noise parameters (Q_angle, Q_bias, R_measure)

- **MAX30102 Bio-sensor Driver** with signal processing
  - DC removal filter (high-pass, 0.5Hz cutoff)
  - Moving average filter (low-pass, 8-sample window)
  - Adaptive peak detection for heart rate
  - Ratio-of-ratios SpO2 estimation

- **HC-05 Bluetooth Data Streaming**
  - JSON-formatted data packets
  - Auto-transmit every 20 seconds
  - Manual trigger via KEY3
  - Toggle on/off via KEY4

- **Fully HAL-based**, compatible with STM32CubeMX code generation

## Algorithms

### Kalman Filter (MPU6050)

A 1-D linear Kalman filter fuses gyroscope and accelerometer data for robust angle estimation:

- **State vector**: `[angle, gyro_bias]^T`
- **Prediction**: angle integrates gyro rate (minus estimated bias)
- **Measurement**: angle from accelerometer via `atan2`
- **Tunable parameters**: process noise covariance (Q_angle, Q_bias) and measurement noise covariance (R_measure)

### Heart Rate Detection (MAX30102)

```
IR/Red Raw → DC Removal (HPF) → Moving Average (LPF) → Adaptive Peak Detection → HR/SpO2
```

- **DC Removal**: removes baseline wander from optical signal
- **Moving Average**: smoothes high-frequency noise
- **Peak Detection**: adaptive threshold crossing with state machine
- **Heart Rate**: averaged from last 4 inter-beat intervals
- **SpO2**: `SpO2 ≈ 104 - 17 × R` where `R = (AC_red/DC_red) / (AC_ir/DC_ir)`

## Pin Configuration (CubeMX)

Open the `.ioc` file in STM32CubeMX to view/modify the pinout:

| Peripheral | Pin       | Mode              |
|------------|-----------|-------------------|
| I2C1_SCL   | PB6       | Alternate Open-Drain |
| I2C1_SDA   | PB7       | Alternate Open-Drain |
| USART1_TX  | PA9       | Alternate Push-Pull |
| USART1_RX  | PA10      | Input (pull-up)   |
| KEY1       | PA4       | Input (pull-up)   |
| KEY2       | PA5       | Input (pull-up)   |
| KEY3       | PB4       | Input (pull-up)   |
| KEY4       | PB5       | Input (pull-up)   |
| SYS_SWDIO  | PA13      | Serial Wire Debug |
| SYS_SWCLK  | PA14      | Serial Wire Debug |

### Clock Configuration (72MHz)

```
HSE (8 MHz) → PLL (×9) → PLLCLK (72 MHz) → SYSCLK (72 MHz)
                                          → AHB  (72 MHz)
                                          → APB1 (36 MHz)
                                          → APB2 (72 MHz)
```

## Build & Flash

### Prerequisites

- **ARM GNU Toolchain**: `arm-none-eabi-gcc` (recommended: ARM GNU Toolchain 12.2 or later)
- **OpenOCD** or **ST-LINK Utility** for flashing
- **STM32CubeMX** (optional, for generating HAL drivers)

### Directory Setup

Before building, copy or generate the HAL drivers:

```bash
# Option 1: Use CubeMX to generate the project, then replace Core/
# Option 2: Manually copy HAL from an STM32CubeF1 package:

git clone https://github.com/STMicroelectronics/STM32CubeF1.git
cp -r STM32CubeF1/Drivers/STM32F1xx_HAL_Driver Drivers/
cp -r STM32CubeF1/Drivers/CMSIS Drivers/
```

### Build

```bash
make clean
make all
```

### Flash via ST-Link

```bash
# Using OpenOCD
make flash

# Using ST-Flash utility
make stflash

# Manual
st-flash write build/stm32f1_health_monitor.bin 0x08000000
```

## Usage

1. Power on the system
2. The OLED will display the initialization status of each sensor
3. Navigate pages:
   - **KEY1 (PA4)** short press: Next page
   - **KEY2 (PA5)** short press: Previous page
   - **KEY3 (PB4)** short press: Send data via Bluetooth
   - **KEY4 (PB5)** short press: Toggle auto-send on/off
   - **KEY1 long press**: Reset heart rate detector
   - **KEY2 long press**: Recalibrate MPU6050
4. Bluetooth data is automatically sent every 20 seconds
5. Connect to HC-05 from a phone/PC (default PIN: 1234)
6. Data format (JSON): `{"HR":72,"SpO2":98,"Pitch":3.45,"Roll":-1.23,"Temp":36.5,"Ax":0.12,"Ay":0.05,"Az":9.78}`

## Project Structure

```
stm32f1_health_monitor/
├── Core/
│   ├── Inc/                    # Header files
│   │   ├── main.h              #   Main header, pin definitions
│   │   ├── oled.h              #   OLED display driver
│   │   ├── oledfont.h          #   Font data declarations
│   │   ├── mpu6050.h           #   MPU6050 IMU driver
│   │   ├── kalman.h            #   Kalman filter
│   │   ├── max30102.h          #   MAX30102 bio-sensor driver
│   │   ├── algorithm.h         #   Signal processing algorithms
│   │   ├── hc05.h              #   HC-05 Bluetooth driver
│   │   ├── ui.h                #   OLED UI manager
│   │   └── key.h               #   Key input driver
│   ├── Src/                    # Source files
│   │   ├── main.c              #   Main application
│   │   ├── oled.c              #   OLED driver implementation
│   │   ├── oledfont.c          #   Font data (6x8 + 8x16 ASCII)
│   │   ├── mpu6050.c           #   MPU6050 driver + Kalman fusion
│   │   ├── kalman.c            #   Kalman filter implementation
│   │   ├── max30102.c          #   MAX30102 driver implementation
│   │   ├── algorithm.c         #   HR/SpO2 algorithms
│   │   ├── hc05.c              #   HC-05 driver implementation
│   │   ├── ui.c                #   3-page UI implementation
│   │   ├── key.c               #   Debounced key scanner
│   │   ├── system_stm32f1xx.c  #   System init (CMSIS)
│   │   └── syscalls.c          #   printf retarget to UART
│   └── Startup/
│       └── startup_stm32f103c8tx.s  # Vector table + reset handler
├── Drivers/                    # HAL Library (from CubeMX / STM32CubeF1)
│   ├── CMSIS/
│   └── STM32F1xx_HAL_Driver/
├── STM32F103C8Tx_FLASH.ld      # Linker script (64K Flash, 20K RAM)
├── Makefile                    # GCC Makefile
├── .gitignore
└── README.md
```

## Troubleshooting

| Issue                           | Solution                                    |
|---------------------------------|---------------------------------------------|
| OLED not displaying             | Check I2C pull-up resistors (4.7k on SDA/SCL) |
| MPU6050 init fails (WHOAMI)     | Verify AD0 pin is grounded                  |
| MAX30102 no data                | Ensure finger is placed firmly on sensor    |
| HC-05 not responding            | Check baud rate (9600 default), AT mode     |
| "No Sensor" on OLED             | Run I2C scanner to verify addresses         |
| Flash write fails               | Check ST-Link connections (SWDIO, SWCLK, GND) |

## License

MIT License
