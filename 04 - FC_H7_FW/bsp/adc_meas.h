/**
 * @file  adc_meas.h
 * @brief Battery voltage and the currents of the two ESCs: ADC1, with the reference measured by ADC3.
 *
 * ADC1 converts the three pins and ADC3 the internal reference (on this chip only ADC3 reaches it), 16 bits, mean of 16. From
 * the reference and its factory calibration comes the real VREF+, so the 3.3 V supply and its tolerance do not count. A read
 * gives the conversions started by the read before (2.4 ms, meanwhile nobody waits). Channels: board_pins.h. The pins are in
 * analog mode since the reset.
 */
#ifndef ADC_MEAS_H
#define ADC_MEAS_H

typedef struct {
    float vbat;             /**< V at the pin, after the divider  */
    float cur[2];           /**< V at the pin: ESC link A, B      */
    float vref;             /**< V, real VREF+                    */
} adc_meas_t;

/** Before the scheduler: about 50 ms of calibration, the watchdog is fed. 0 = ok */
int adc_meas_init(void);
/** 0 = a new sample. Not 0: not finished, never started, or a reference out of 3.0 to 3.6 V. From one task only. */
int adc_meas_read(adc_meas_t *m);

#endif /* ADC_MEAS_H */
