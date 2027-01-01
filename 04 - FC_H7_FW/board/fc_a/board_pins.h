/**
 * @file  board_pins.h
 * @brief Pins of the ACwing FC (STM32H743VIT6, LQFP-100): every signal of the hardware pin map.
 *
 * The CI (Tests/check_pins.py) compares this table with ACwing_FC_pinmap.md, a copy from the hardware repository,
 * and the alternate functions with pin_af.csv, from ST's pin data. A wrong or missing pin fails the build.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#define BOARD_NAME          "ACwing FC rev A"
#define BOARD_HSE_HZ        16000000u      /**< crystal */
#define BOARD_HSE_BYPASS    0
#define BOARD_CONSOLE       0              /**< USART3 goes to the BLE bridge: no text there */
#define BOARD_HW_REV        'A'            /**< revision this image is for; the board says its own: board_rev.h */
#define BOARD_REV_PORT      GPIOE          /**< PE7, PE8, PE9: open on rev A */
#define BOARD_REV_PIN       7u
#define BOARD_LINK_USART    3              /**< to the BLE bridge */

#define BOARD_CH_VBAT       19u            /**< channels of ADC1; the divider is 100k/10k */
#define BOARD_CH_CUR_A      4u
#define BOARD_CH_CUR_B      8u
#define BOARD_CUR_V_PER_A   0.0098f        /**< at the pin: 10 mV/A of the ACwing 4-in-1 ESC (INA240A3, 0.2 mOhm) x 470k / 480k (R71, R72). Another ESC: its own value x 0.979 */
#define BOARD_CUR_ZERO_MAX_V 0.120f        /**< at rest 13 to 88 mV: 69 mV of R71, R72 (470k to 3V3_D), offset of the ESC, ground of the board. An open wire reads above 2 V */
#define BOARD_CUR_FULL_V    2.0f           /**< 197 A, more than the 4-in-1 carries for seconds (4 x 45 A). Above: an open wire */

/** 3x3 by rows, axes of the sensor -> body (x forward = ESC edge, y left, z up). From the hardware
 *  repository, handover of 2026-12-31, not from a measurement. Both IMUs are on the bottom:
 *  IMU1 (U5) x to the left, y forward, z down; IMU2 (U6) x forward, y to the right, z down. The compass (U8) x to the right,
 *  y backward, z up: its axes are left-handed, so its determinant is -1 (ADR 0029) */
#define BOARD_IMU_MAP       { 0.0f, 1.0f, 0.0f,   1.0f, 0.0f, 0.0f,   0.0f, 0.0f, -1.0f }
#define BOARD_IMU2_MAP      { 1.0f, 0.0f, 0.0f,   0.0f, -1.0f, 0.0f,   0.0f, 0.0f, -1.0f }
#define BOARD_MAG_MAP       { 0.0f, -1.0f, 0.0f,   -1.0f, 0.0f, 0.0f,   0.0f, 0.0f, 1.0f }
#define BOARD_COMPASS_NEEDED 1             /**< no attitude, so no arming, without it */

#define BOARD_QW_SWITCH      1             /**< each Qwiic port has a regulator with enable and power good */
#define BOARD_BUZZER        1              /**< active 5 V buzzer on BUZ+ and BUZ-: high = sound */

/** X(net, port, pin, function, alternate function, state set at start-up and by the fault handler: see pins.h) */
#define BOARD_PINS(X) \
    X(IMU2_SCK,     E, 2,  SPI4_SCK,            5,     KEEP) \
    X(IMU2_CS,      E, 3,  GPIO,                NO_AF, HIGH) \
    X(IMU_SYNC,     E, 4,  TIM15_CH1N,          4,     KEEP) \
    X(IMU2_MISO,    E, 5,  SPI4_MISO,           5,     KEEP) \
    X(IMU2_MOSI,    E, 6,  SPI4_MOSI,           5,     KEEP) \
    X(IMU2_INT1,    C, 13, GPIO,                NO_AF, KEEP) \
    X(QWA_FLT,      C, 14, GPIO,                NO_AF, KEEP) \
    X(QWB_FLT,      C, 15, GPIO,                NO_AF, KEEP) \
    X(HSE_IN,       H, 0,  RCC_OSC_IN,          NO_AF, KEEP) \
    X(HSE_OUT,      H, 1,  RCC_OSC_OUT,         NO_AF, KEEP) \
    X(QWA_EN,       C, 0,  GPIO,                NO_AF, LOW) \
    X(QWB_EN,       C, 1,  GPIO,                NO_AF, LOW) \
    X(VBUS_SNS,     C, 2,  ADC3_INP0,           NO_AF, KEEP) \
    X(M5_MCU,       A, 0,  TIM5_CH1,            2,     LOW) \
    X(M6_MCU,       A, 1,  TIM5_CH2,            2,     LOW) \
    X(M7_MCU,       A, 2,  TIM5_CH3,            2,     LOW) \
    X(M8_MCU,       A, 3,  TIM5_CH4,            2,     LOW) \
    X(5V_SNS,       A, 4,  ADC1_INP18,          NO_AF, KEEP) \
    X(VBAT_SNS,     A, 5,  ADC1_INP19,          NO_AF, KEEP) \
    X(M1_MCU,       A, 6,  TIM3_CH1,            2,     LOW) \
    X(M2_MCU,       A, 7,  TIM3_CH2,            2,     LOW) \
    X(CUR_A,        C, 4,  ADC1_INP4,           NO_AF, KEEP) \
    X(CUR_B,        C, 5,  ADC1_INP8,           NO_AF, KEEP) \
    X(M3_MCU,       B, 0,  TIM3_CH3,            2,     LOW) \
    X(M4_MCU,       B, 1,  TIM3_CH4,            2,     LOW) \
    X(BUZZER,       E, 13, TIM1_CH3,            1,     LOW) \
    X(SENS_SCL,     B, 10, I2C2_SCL,            4,     KEEP) \
    X(SENS_SDA,     B, 11, I2C2_SDA,            4,     KEEP) \
    X(TLM_A,        B, 12, UART5_RX,            14,    KEEP) \
    X(WB_BOOT0,     B, 14, GPIO,                NO_AF, LOW) \
    X(TLM_B,        B, 15, USART1_RX,           4,     KEEP) \
    X(BLE_TX,       D, 8,  USART3_TX,           7,     KEEP) \
    X(BLE_RX,       D, 9,  USART3_RX,           7,     KEEP) \
    X(WB_NRST,      D, 10, GPIO,                NO_AF, OPEN) \
    X(BLE_CTS,      D, 11, USART3_CTS,          7,     KEEP) \
    X(BLE_RTS,      D, 12, USART3_RTS,          7,     KEEP) \
    X(BARO_INT,     D, 13, GPIO,                NO_AF, KEEP) \
    X(LED_DIN,      D, 14, TIM4_CH3,            2,     LOW) \
    X(MAG_DRDY,     D, 15, GPIO,                NO_AF, KEEP) \
    X(UART6_TX,     C, 6,  USART6_TX,           7,     KEEP) \
    X(UART6_RX,     C, 7,  USART6_RX,           7,     KEEP) \
    X(SD_D0,        C, 8,  SDMMC1_D0,           12,    KEEP) \
    X(SD_D1,        C, 9,  SDMMC1_D1,           12,    KEEP) \
    X(USB_DM,       A, 11, USB_OTG_FS_DM,       10,    KEEP) \
    X(USB_DP,       A, 12, USB_OTG_FS_DP,       10,    KEEP) \
    X(SWDIO,        A, 13, DEBUG_JTMS-SWDIO,    0,     KEEP) \
    X(SWCLK,        A, 14, DEBUG_JTCK-SWCLK,    0,     KEEP) \
    X(SD_D2,        C, 10, SDMMC1_D2,           12,    KEEP) \
    X(SD_D3,        C, 11, SDMMC1_D3,           12,    KEEP) \
    X(SD_CK_MCU,    C, 12, SDMMC1_CK,           12,    KEEP) \
    X(RC_RX_MCU,    D, 0,  UART4_RX,            8,     KEEP) \
    X(RC_TX_MCU,    D, 1,  UART4_TX,            8,     KEEP) \
    X(SD_CMD,       D, 2,  SDMMC1_CMD,          12,    KEEP) \
    X(SD_DET,       D, 3,  GPIO,                NO_AF, KEEP) \
    X(AUX_TX_MCU,   D, 5,  USART2_TX,           7,     KEEP) \
    X(AUX_RX_MCU,   D, 6,  USART2_RX,           7,     KEEP) \
    X(IMU1_MOSI,    D, 7,  SPI1_MOSI,           5,     KEEP) \
    X(IMU1_SCK,     B, 3,  SPI1_SCK,            5,     KEEP) \
    X(IMU1_MISO,    B, 4,  SPI1_MISO,           5,     KEEP) \
    X(IMU1_CS,      B, 5,  GPIO,                NO_AF, HIGH) \
    X(QWB_SCL,      B, 6,  I2C4_SCL,            6,     KEEP) \
    X(QWB_SDA,      B, 7,  I2C4_SDA,            6,     KEEP) \
    X(QWA_SCL,      B, 8,  I2C1_SCL,            4,     KEEP) \
    X(QWA_SDA,      B, 9,  I2C1_SDA,            4,     KEEP) \
    X(IMU1_INT1,    E, 0,  GPIO,                NO_AF, KEEP) \
    X(LED_STAT,     E, 1,  GPIO,                NO_AF, LOW)

#endif /* BOARD_PINS_H */
