/**
 * @file  board_pins.h
 * @brief Pins used on the NUCLEO-H753ZI and NUCLEO-H743ZI2, the same board (first start of the code, before the flight board exists).
 *
 * The Ethernet PHY of the NUCLEO drives PA1 and PA7, which are motor outputs on the FC: here every motor pin is an
 * input with a pull-down, never an output. IMU1 is on the pins of the flight board, for a breakout board. The link to the
 * BLE bridge is on USART2, because USART3 is the serial port of the ST-LINK: pins D52 to D55 and D57.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#define BOARD_NAME          "NUCLEO-H753ZI/H743ZI2"
#define BOARD_HSE_HZ        8000000u       /**< clock from the ST-LINK */
#define BOARD_HSE_BYPASS    1
#define BOARD_CONSOLE       1              /**< USART3 on the ST-LINK serial port, 115200 baud */
#define BOARD_HW_REV        'N'            /**< letter shown by the app: a bench board */
#define BOARD_LINK_USART    2              /**< to the BLE bridge: a NUCLEO-WB55 */

/** X(net, port, pin, function, alternate function, state set at start-up and by the fault handler: see pins.h) */
#define BOARD_PINS(X) \
    X(M1_MCU,       A, 6,  GPIO,                NO_AF, PULLDOWN) \
    X(M2_MCU,       A, 7,  GPIO,                NO_AF, PULLDOWN) \
    X(M3_MCU,       B, 0,  GPIO,                NO_AF, PULLDOWN) \
    X(M4_MCU,       B, 1,  GPIO,                NO_AF, PULLDOWN) \
    X(M5_MCU,       A, 0,  GPIO,                NO_AF, PULLDOWN) \
    X(M6_MCU,       A, 1,  GPIO,                NO_AF, PULLDOWN) \
    X(M7_MCU,       A, 2,  GPIO,                NO_AF, PULLDOWN) \
    X(M8_MCU,       A, 3,  GPIO,                NO_AF, PULLDOWN) \
    X(CONSOLE_TX,   D, 8,  USART3_TX,           7,     KEEP) \
    X(BLE_TX,       D, 5,  USART2_TX,           7,     KEEP) \
    X(BLE_RX,       D, 6,  USART2_RX,           7,     KEEP) \
    X(BLE_CTS,      D, 3,  USART2_CTS,          7,     KEEP) \
    X(BLE_RTS,      D, 4,  USART2_RTS,          7,     KEEP) \
    X(WB_NRST,      E, 4,  GPIO,                NO_AF, OPEN) \
    X(IMU1_MOSI,    D, 7,  SPI1_MOSI,           5,     KEEP) \
    X(IMU1_SCK,     B, 3,  SPI1_SCK,            5,     KEEP) \
    X(IMU1_MISO,    B, 4,  SPI1_MISO,           5,     KEEP) \
    X(IMU1_CS,      B, 5,  GPIO,                NO_AF, HIGH) \
    X(IMU1_INT1,    E, 0,  GPIO,                NO_AF, KEEP) \
    X(LED_STAT,     E, 1,  GPIO,                NO_AF, LOW)

#endif /* BOARD_PINS_H */
