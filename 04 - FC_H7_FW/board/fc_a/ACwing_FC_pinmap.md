# ACwing FC rev A – pin map

Generated from `01 - FC_KiCadProj/generator/design.py` by `pinmap.py`; do not edit by hand. The peripheral of every pin is checked against the ST pin data by `check_pins.py`. History: identical to the former FC rev B, pin by pin.

## STM32H743VIT6 (U4, LQFP-100)

| Pin | Port | Net | Peripheral | Use |
|---|---|---|---|---|
| 1 | PE2 | IMU2_SCK | SPI4_SCK | IMU 2 |
| 2 | PE3 | IMU2_CS |  | chip select IMU 2 |
| 3 | PE4 | IMU_SYNC | TIM15_CH1N | common sampling trigger, to INT2 of both IMUs through 1 kΩ |
| 4 | PE5 | IMU2_MISO | SPI4_MISO | IMU 2 |
| 5 | PE6 | IMU2_MOSI | SPI4_MOSI | IMU 2 |
| 6 | VBAT | 3V3_D |  | supply |
| 7 | PC13 | IMU2_INT1 |  | data ready IMU 2 |
| 8 | PC14 | QWA_FLT |  | Qwiic A power good, valid only while EN is high; needs the internal pull-up |
| 9 | PC15 | QWB_FLT |  | Qwiic B power good, as Qwiic A |
| 10 | VSS | GND |  | ground |
| 11 | VDD | 3V3_D |  | supply |
| 12 | PH0 | HSE_IN | RCC_OSC_IN | 16 MHz crystal |
| 13 | PH1 | HSE_OUT | RCC_OSC_OUT | 16 MHz crystal |
| 14 | NRST | NRST |  | pad RST (TP3) |
| 15 | PC0 | QWA_EN |  | Qwiic A supply on (high) |
| 16 | PC1 | QWB_EN |  | Qwiic B supply on (high) |
| 17 | PC2_C | VBUS_SNS | ADC3_INP0 | USB voltage, divider 47 k / 47 k |
| 19 | VSSA | GND |  | ground |
| 20 | VREF+ | VREF |  | ADC reference, from 3V3_A through 47 Ω |
| 21 | VDDA | 3V3_A |  | analog supply, from 3V3_D through FB3 |
| 22 | PA0 | M5_MCU | TIM5_CH1 | motor 5, J2 pin 5, 100 Ω, 220 kΩ to ground |
| 23 | PA1 | M6_MCU | TIM5_CH2 | motor 6, J2 pin 6, 100 Ω, 220 kΩ to ground |
| 24 | PA2 | M7_MCU | TIM5_CH3 | motor 7, J2 pin 7, 100 Ω, 220 kΩ to ground |
| 25 | PA3 | M8_MCU | TIM5_CH4 | motor 8, J2 pin 8, 100 Ω, 220 kΩ to ground |
| 26 | VSS | GND |  | ground |
| 27 | VDD | 3V3_D |  | supply |
| 28 | PA4 | 5V_SNS | ADC1_INP18 | 5 V rail, divider 47 k / 47 k |
| 29 | PA5 | VBAT_SNS | ADC1_INP19 | battery voltage, divider 100 k / 10 k |
| 30 | PA6 | M1_MCU | TIM3_CH1 | motor 1, J1 pin 5, 100 Ω, 220 kΩ to ground |
| 31 | PA7 | M2_MCU | TIM3_CH2 | motor 2, J1 pin 6, 100 Ω, 220 kΩ to ground |
| 32 | PC4 | CUR_A | ADC1_INP4 | ESC A current, 10 kΩ + 10 nF, 470 kΩ to 3V3_D |
| 33 | PC5 | CUR_B | ADC1_INP8 | ESC B current, 10 kΩ + 10 nF, 470 kΩ to 3V3_D |
| 34 | PB0 | M3_MCU | TIM3_CH3 | motor 3, J1 pin 7, 100 Ω, 220 kΩ to ground |
| 35 | PB1 | M4_MCU | TIM3_CH4 | motor 4, J1 pin 8, 100 Ω, 220 kΩ to ground |
| 43 | PE13 | BUZZER | TIM1_CH3 | buzzer, switches BUZ− to ground through Q2 (high = on) |
| 46 | PB10 | SENS_SCL | I2C2_SCL | barometer and compass |
| 47 | PB11 | SENS_SDA | I2C2_SDA | barometer and compass |
| 48 | VCAP | VCAP |  | core supply capacitor 2.2 µF |
| 49 | VSS | GND |  | ground |
| 50 | VDD | 3V3_D |  | supply |
| 51 | PB12 | TLM_A | UART5_RX | telemetry of ESC A (receive) |
| 53 | PB14 | WB_BOOT0 |  | BOOT0 of the BLE module, 10 kΩ to ground |
| 54 | PB15 | TLM_B | USART1_RX | telemetry of ESC B (receive) |
| 55 | PD8 | BLE_TX | USART3_TX | to the BLE module (its PA10) |
| 56 | PD9 | BLE_RX | USART3_RX | from the BLE module (its PA9) |
| 57 | PD10 | WB_NRST |  | reset of the BLE module |
| 58 | PD11 | BLE_CTS | USART3_CTS | flow control (module PA12) |
| 59 | PD12 | BLE_RTS | USART3_RTS | flow control (module PA11) |
| 60 | PD13 | BARO_INT |  | data ready barometer |
| 61 | PD14 | LED_DIN | TIM4_CH3 | **red LED7 (ERR)**, high = on, plain output or PWM |
| 62 | PD15 | MAG_DRDY |  | data ready compass |
| 63 | PC6 | UART6_TX |  | spare port, pad TX (TP13) |
| 64 | PC7 | UART6_RX |  | spare port, pad RX (TP14) |
| 65 | PC8 | SD_D0 | SDMMC1_D0 | microSD |
| 66 | PC9 | SD_D1 | SDMMC1_D1 | microSD |
| 70 | PA11 | USB_DM | USB_OTG_FS_DM | USB-C through U14 |
| 71 | PA12 | USB_DP | USB_OTG_FS_DP | USB-C through U14 |
| 72 | PA13 | SWDIO | DEBUG_JTMS-SWDIO | pad DIO (TP1) |
| 73 | VCAP | VCAP |  | core supply capacitor 2.2 µF |
| 74 | VSS | GND |  | ground |
| 75 | VDD | 3V3_D |  | supply |
| 76 | PA14 | SWCLK | DEBUG_JTCK-SWCLK | pad CLK (TP2) |
| 78 | PC10 | SD_D2 | SDMMC1_D2 | microSD |
| 79 | PC11 | SD_D3 | SDMMC1_D3 | microSD |
| 80 | PC12 | SD_CK_MCU | SDMMC1_CK | microSD |
| 81 | PD0 | RC_RX_MCU | UART4_RX | J5 pin 3 (receive) |
| 82 | PD1 | RC_TX_MCU | UART4_TX | J5 pin 4 (send) |
| 83 | PD2 | SD_CMD | SDMMC1_CMD | microSD |
| 84 | PD3 | SD_DET |  | card detect contact |
| 86 | PD5 | AUX_TX_MCU | USART2_TX | J6 pin 4 (send) |
| 87 | PD6 | AUX_RX_MCU | USART2_RX | J6 pin 3 (receive) |
| 88 | PD7 | IMU1_MOSI | SPI1_MOSI | IMU 1 |
| 89 | PB3 | IMU1_SCK | SPI1_SCK | IMU 1 |
| 90 | PB4 | IMU1_MISO | SPI1_MISO | IMU 1 |
| 91 | PB5 | IMU1_CS |  | chip select IMU 1 |
| 92 | PB6 | QWB_SCL | I2C4_SCL | J4 pin 4 |
| 93 | PB7 | QWB_SDA | I2C4_SDA | J4 pin 3 |
| 94 | BOOT0 | BOOT0 |  | BOOT button SW1, 10 kΩ to ground |
| 95 | PB8 | QWA_SCL | I2C1_SCL | J3 pin 4 |
| 96 | PB9 | QWA_SDA | I2C1_SDA | J3 pin 3 |
| 97 | PE0 | IMU1_INT1 |  | data ready IMU 1 |
| 98 | PE1 | LED_STAT |  | **yellow LED6 (STAT)**, high = on |
| 99 | VSS | GND |  | ground |
| 100 | VDD | 3V3_D |  | supply |

**Not connected (16):** PC3_C (18), PB2 (36), PE7 (37), PE8 (38), PE9 (39), PE10 (40), PE11 (41), PE12 (42), PE14 (44), PE15 (45), PB13 (52), PA8 (67), PA9 (68), PA10 (69), PA15 (77), PD4 (85).

## Interrupt lines

Two ports with the same pin number share one EXTI line of the H7.

| Line | Nets |
|---|---|
| 0 | IMU1_INT1 (PE0) |
| 3 | SD_DET (PD3) |
| 13 | IMU2_INT1 (PC13), BARO_INT (PD13) **conflict: poll one of them** |
| 14 | QWA_FLT (PC14) |
| 15 | QWB_FLT (PC15), MAG_DRDY (PD15) **conflict: poll one of them** |

## STM32WB5MMG (U13, BLE module)

| Module pin | Port | Net | Goes to |
|---|---|---|---|
| 10 | NRST | WB_NRST | H7 PD10 (pin 57), pad TP8 |
| 13 | PH3-BOOT0 | WB_BOOT0 | H7 PB14 (pin 53) |
| 25 | PA13 | WB_SWDIO | pad TP6 |
| 26 | PA14 | WB_SWCLK | pad TP7 |
| 28 | PA10 | BLE_TX | H7 PD8 (pin 55) |
| 29 | PA12 | BLE_CTS | H7 PD11 (pin 58) |
| 30 | PA11 | BLE_RTS | H7 PD12 (pin 59) |
| 51 | PA9 | BLE_RX | H7 PD9 (pin 56) |

Every other GPIO of the module is open. PD8 (pin 75) is tied to ground on the board: never drive it high.

## I²C addresses

| Bus | Device | Address (7 bit) |
|---|---|---|
| I2C2 | LPS22DF barometer | 0x5D |
| I2C2 | IIS2MDC compass | 0x1E |
| I2C1 | Qwiic A (J3) | external |
| I2C4 | Qwiic B (J4) | external |
