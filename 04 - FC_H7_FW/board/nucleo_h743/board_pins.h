/**
 * @file  board_pins.h
 * @brief Pins used on the NUCLEO-H753ZI and NUCLEO-H743ZI2, the same board (first start of the code, before the flight board exists).
 *
 * The Ethernet PHY of the NUCLEO drives PA1 and PA7, which are motor outputs on the FC, so the outputs are on other pins of
 * the same timers: 1-4 on PC6, PC7, PB0 and PC9 (PC8 is the data line of the microSD card), 5 and 8 on their own PA0 and PA3. Outputs 6 and 7 have no pin here: inputs with a
 * pull-down, as all of them until the timers start. IMU1 is on the pins of the flight board, for a breakout board. The link to the
 * BLE bridge is on USART2, because USART3 is the serial port of the ST-LINK: pins D52 to D55 and D57. USB: the user connector,
 * not the one of the ST-LINK.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#define BOARD_NAME          "NUCLEO-H753ZI/H743ZI2"
#define BOARD_HSE_HZ        8000000u       /**< clock from the ST-LINK */
#define BOARD_HSE_BYPASS    1
#define BOARD_CONSOLE       1              /**< USART3 on the ST-LINK serial port, 115200 baud */
#define BOARD_HW_REV        'N'            /**< letter shown by the app: a bench board */
#define BOARD_LINK_USART    2              /**< to the BLE bridge, which this board does not have */

#define BOARD_CH_VBAT       19u            /**< ADC1, only with BATT_ENABLE=1: D13, through a 100k/10k divider */
#define BOARD_CH_CUR_A      10u            /**< A1: PC4 and PC5 of the FC are pins of the Ethernet chip */
#define BOARD_CH_CUR_B      5u             /**< A3 */
#define BOARD_CUR_V_PER_A   0.015f
#define BOARD_CUR_ZERO_MAX_V 0.040f        /**< no bias resistor */
#define BOARD_CUR_FULL_V    3.2f

/** 3x3 by rows, axes of the sensor -> body. The body is the IMU of the breakout board. Compass: the one of an X-NUCLEO-IKS4A1
 *  mounted like the IMU of an X-NUCLEO-IKS4A1 (left-handed axes, ADR 0029) */
#define BOARD_IMU_MAP       { 1.0f, 0.0f, 0.0f,   0.0f, 1.0f, 0.0f,   0.0f, 0.0f, 1.0f }
#define BOARD_IMU2_MAP      BOARD_IMU_MAP  /**< second breakout board, mounted like the first */
#define BOARD_MAG_MAP       { -1.0f, 0.0f, 0.0f,   0.0f, 1.0f, 0.0f,   0.0f, 0.0f, 1.0f }
#define BOARD_COMPASS_NEEDED 0             /**< the bench goes on without one */

#define BOARD_QW_SWITCH      0             /**< the supply of the Qwiic devices is the 3V3 of the NUCLEO */
#define BOARD_BUZZER        0

/** X(net, port, pin, function, alternate function, state set at start-up and by the fault handler: see pins.h) */
#define BOARD_PINS(X) \
    X(M1_MCU,       C, 6,  TIM3_CH1,            2,     PULLDOWN) \
    X(M2_MCU,       C, 7,  TIM3_CH2,            2,     PULLDOWN) \
    X(M3_MCU,       B, 0,  TIM3_CH3,            2,     PULLDOWN) \
    X(M4_MCU,       C, 9,  TIM3_CH4,            2,     PULLDOWN) \
    X(M5_MCU,       A, 0,  TIM5_CH1,            2,     PULLDOWN) \
    X(M6_MCU,       A, 1,  GPIO,                NO_AF, PULLDOWN) \
    X(M7_MCU,       A, 2,  GPIO,                NO_AF, PULLDOWN) \
    X(M8_MCU,       A, 3,  TIM5_CH4,            2,     PULLDOWN) \
    X(TLM_A,        B, 12, UART5_RX,            14,    KEEP) \
    X(TLM_B,        B, 15, USART1_RX,           4,     KEEP) \
    X(VBAT_SNS,     A, 5,  ADC1_INP19,          NO_AF, KEEP) \
    X(CUR_A,        C, 0,  ADC1_INP10,          NO_AF, KEEP) \
    X(CUR_B,        B, 1,  ADC1_INP5,           NO_AF, KEEP) \
    X(SENS_SCL,     B, 10, I2C2_SCL,            4,     KEEP) \
    X(SENS_SDA,     B, 11, I2C2_SDA,            4,     KEEP) \
    X(QWA_SCL,      B, 8,  I2C1_SCL,            4,     KEEP) \
    X(QWA_SDA,      B, 9,  I2C1_SDA,            4,     KEEP) \
    X(QWB_SCL,      B, 6,  I2C4_SCL,            6,     KEEP) \
    X(QWB_SDA,      B, 7,  I2C4_SDA,            6,     KEEP) \
    X(SD_D0,        C, 8,  SDMMC1_D0,           12,    KEEP) \
    X(SD_CK_MCU,    C, 12, SDMMC1_CK,           12,    KEEP) \
    X(SD_CMD,       D, 2,  SDMMC1_CMD,          12,    KEEP) \
    X(USB_DM,       A, 11, USB_OTG_FS_DM,       10,    KEEP) \
    X(USB_DP,       A, 12, USB_OTG_FS_DP,       10,    KEEP) \
    X(RC_RX_MCU,    D, 0,  UART4_RX,            8,     KEEP) \
    X(CONSOLE_TX,   D, 8,  USART3_TX,           7,     KEEP) \
    X(BLE_TX,       D, 5,  USART2_TX,           7,     KEEP) \
    X(BLE_RX,       D, 6,  USART2_RX,           7,     KEEP) \
    X(BLE_CTS,      D, 3,  USART2_CTS,          7,     KEEP) \
    X(BLE_RTS,      D, 4,  USART2_RTS,          7,     KEEP) \
    X(WB_NRST,      E, 4,  GPIO,                NO_AF, OPEN) \
    X(WB_BOOT0,     E, 10, GPIO,                NO_AF, LOW) \
    X(IMU1_MOSI,    D, 7,  SPI1_MOSI,           5,     KEEP) \
    X(IMU1_SCK,     B, 3,  SPI1_SCK,            5,     KEEP) \
    X(IMU1_MISO,    B, 4,  SPI1_MISO,           5,     KEEP) \
    X(IMU1_CS,      B, 5,  GPIO,                NO_AF, HIGH) \
    X(IMU1_INT1,    E, 0,  GPIO,                NO_AF, KEEP) \
    X(IMU2_SCK,     E, 2,  SPI4_SCK,            5,     KEEP) \
    X(IMU2_CS,      E, 3,  GPIO,                NO_AF, HIGH) \
    X(IMU2_MISO,    E, 5,  SPI4_MISO,           5,     KEEP) \
    X(IMU2_MOSI,    E, 6,  SPI4_MOSI,           5,     KEEP) \
    X(IMU2_INT1,    C, 13, GPIO,                NO_AF, KEEP) \
    X(LED_DIN,      B, 14, GPIO,                NO_AF, LOW)  /* red LED LD3 */ \
    X(LED_STAT,     E, 1,  GPIO,                NO_AF, LOW)

#endif /* BOARD_PINS_H */
