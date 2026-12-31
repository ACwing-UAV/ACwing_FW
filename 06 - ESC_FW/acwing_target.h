#ifdef ACWING_ESC_F421
/* ACwing 4-in-1 ESC rev A: pins of AT32DEV_F421, current amplifier INA240A3 on 0.3 mOhm (15 mV/A). */
#define FIRMWARE_NAME "ACwing ESC  "
#define FILE_NAME "ACWING_ESC_F421"
#define DEAD_TIME 60                       /* 500 ns at 120 MHz: at least 400 ns for gate resistors up to 10 Ohm */
#define HARDWARE_GROUP_AT_B
#define HARDWARE_GROUP_AT_045
#define USE_SERIAL_TELEMETRY
#define CURRENT_ADC_CHANNEL ADC_CHANNEL_3
#define CURRENT_ADC_PIN GPIO_PINS_3
#define VOLTAGE_ADC_CHANNEL ADC_CHANNEL_6
#define VOLTAGE_ADC_PIN GPIO_PINS_6
#define MILLIVOLT_PER_AMP 15               /* AM32 has 20 */
#define CURRENT_OFFSET 0
#define TARGET_VOLTAGE_DIVIDER 110         /* 100k and 10k */
#endif

