/**
 * @file  sens_task.c
 */
#include "sens_task.h"
#include "console.h"
#include "fault.h"
#include "i2c_bus.h"
#include "sens_app.h"

static int32_t rd(uint8_t a, uint8_t reg, uint8_t *d, uint16_t n)       { return i2c_bus_read(I2C_BUS_SENS, a, reg, 1u, d, n); }
static int32_t wr(uint8_t a, uint8_t reg, const uint8_t *d, uint16_t n) { return i2c_bus_write(I2C_BUS_SENS, a, reg, 1u, d, n); }
static void reset(void) { i2c_bus_reset(I2C_BUS_SENS); }
static void delay_ms(uint32_t ms) { (void)osDelay(ms); }

static void sens_task(void *arg)
{
    (void)arg;
    static const sens_bus_t b = { rd, wr, reset, delay_ms };
    sens_init(&b);
    uint32_t t = osKernelGetTickCount();
    for (;;) {
        sens_step(osKernelGetTickCount());
        const uint32_t now = osKernelGetTickCount();
        t += SENS_PERIOD_MS;
        if ((int32_t)(t - now) <= 0) t = now + 1u;       /* late, after a restart of a sensor: no burst to catch up */
        (void)osDelayUntil(t);
    }
}

void sens_task_start(osThreadId_t *id)
{
    const osThreadAttr_t a = { .name = "sens", .stack_size = 1024u, .priority = osPriorityBelowNormal };
    *id = osThreadNew(sens_task, NULL, &a);
    if (!*id) fault_stop(FAULT_HEAP);
}

static void report(unsigned which, const char *name)
{
    static uint32_t last[SENS_N];
    sens_info_t i;
    sens_info(which, &i);
    console_str(name);
    console_str(i.ok ? " ok" : i.starts ? " LOST" : " NOT FOUND");
    console_kv("hz", i.samples - last[which]);
    console_kv("err", i.errors);
    console_kv("starts", i.starts);
    last[which] = i.samples;
    if (!i.ok) return;
    if (which == SENS_BARO) {
        console_kd("pa", i.v[0]);
        console_kd("temp", i.v[1]);
    } else {
        console_kd("x_ut", i.v[0]);
        console_kd("y_ut", i.v[1]);
        console_kd("z_ut", i.v[2]);
    }
}

void sens_report(void)
{
    report(SENS_BARO, "baro");
    report(SENS_MAG, "; compass");
    console_str("\r\n");
}
