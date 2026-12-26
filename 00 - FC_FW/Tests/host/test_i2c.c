/*
 * The I2C bus of the IMU (bsp/imu_i2c.c) on a simulated HAL: a DMA read that never ends, or that does not start, must
 * not make the following ones fail too. As in the ST HAL, the handle stays busy from the start of a read until its end or
 * its error, and only HAL_I2C_DeInit frees it before.
 */
#include "imu_i2c.h"
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef enum { OK, NEVER_ENDS, ERROR, NO_START } how_t;
static how_t    s_how;
static int      s_locked, s_free = 1, s_inits, s_clocks, s_stop, s_scl = 1, s_sda = 1, s_unlocked_init;
static uint32_t s_flags;
static uint8_t *s_dma;                                    /* where the DMA writes, NULL = stopped */
static I2C_HandleTypeDef s_h;
uint32_t SystemCoreClock = 64000000u;

osMutexId_t     osMutexNew(const osMutexAttr_t *a) { (void)a; return &s_locked; }
osStatus_t      osMutexAcquire(osMutexId_t m, uint32_t ms) { (void)m; (void)ms; if (!s_free || s_locked) return osErrorTimeout; s_locked = 1; return osOK; }
osStatus_t      osMutexRelease(osMutexId_t m) { (void)m; CHECK(s_locked, "released without the lock"); s_locked = 0; return osOK; }
osKernelState_t osKernelGetState(void) { return osKernelRunning; }
osThreadId_t    osThreadGetId(void) { return &s_flags; }
uint32_t        osThreadFlagsSet(osThreadId_t t, uint32_t f) { (void)t; return s_flags |= f; }
uint32_t        osThreadFlagsClear(uint32_t f) { const uint32_t o = s_flags; s_flags &= ~f; return o; }
osStatus_t      osDelay(uint32_t ms) { (void)ms; return osOK; }
void            HAL_Delay(uint32_t ms) { (void)ms; }

uint32_t osThreadFlagsWait(uint32_t f, uint32_t o, uint32_t ms)
{
    (void)o; (void)ms;
    if (s_how == OK)    { memset(s_dma, 0x5A, 4); s_dma = NULL; s_h.busy = 0; imu_i2c_rx_cplt_isr(&s_h); }
    if (s_how == ERROR) { s_dma = NULL; s_h.busy = 0; imu_i2c_error_isr(&s_h); }
    const uint32_t got = s_flags & f;
    s_flags &= ~got;
    return got ? got : osFlagsErrorTimeout;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read_DMA(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n)
{
    (void)a; (void)r; (void)s; (void)n;
    if (h->busy || s_how == NO_START) return HAL_BUSY;
    h->busy = 1; s_dma = d;
    return HAL_OK;
}
static HAL_StatusTypeDef polled(const I2C_HandleTypeDef *h) { return h->busy ? HAL_BUSY : HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n, uint32_t ms)
{ (void)a; (void)r; (void)s; (void)d; (void)n; (void)ms; return polled(h); }
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n, uint32_t ms)
{ (void)a; (void)r; (void)s; (void)d; (void)n; (void)ms; return polled(h); }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h) { h->busy = 0; s_dma = NULL; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h) { (void)h; s_inits++; s_unlocked_init += !s_locked; return HAL_OK; }
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *h, uint32_t f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *h, uint32_t f) { (void)h; (void)f; return HAL_OK; }
void HAL_GPIO_Init(int port, GPIO_InitTypeDef *g) { (void)port; (void)g; }
void HAL_GPIO_WritePin(int port, uint16_t pin, GPIO_PinState v)
{
    (void)port;
    if (pin == GPIO_PIN_8) { s_clocks += (!s_scl && v); s_scl = v; }
    else { s_stop += (s_scl && !s_sda && v); s_sda = v; }
}

static uint8_t s_buf[4];
static int32_t rd(how_t how) { s_how = how; memset(s_buf, 0, sizeof s_buf); return imu_i2c_read_dma(0x78, s_buf, sizeof s_buf, 12); }

int main(void)
{
    imu_i2c_bus_init(&s_h);
    sensor_bus_t bus;
    imu_i2c_make_bus(&bus, &s_h, 0x6A);

    CHECK(rd(OK) == 0 && s_buf[0] == 0x5A && s_inits == 0, "a good read");
    CHECK(rd(ERROR) == -1 && s_inits == 0, "an error that the HAL reports: the handle is free, no restart");
    CHECK(rd(OK) == 0, "the read after an error");

    CHECK(rd(NEVER_ENDS) == -1, "a read that never ends");
    CHECK(s_inits == 1 && s_clocks == 10 && s_stop == 1, "the bus restarted once: %d, %d clocks, %d STOP", s_inits, s_clocks, s_stop);
    CHECK(!s_dma, "the DMA does not write in the buffer after the return");
    CHECK(!s_locked && s_unlocked_init == 0, "restarted with the lock, then released");
    CHECK(rd(OK) == 0 && s_buf[3] == 0x5A, "the very next read is good");
    uint8_t v = 0;
    (void)rd(NEVER_ENDS);
    CHECK(bus.read(NULL, 0x0F, &v, 1) == 0, "and so are the other devices of the bus");

    s_inits = 0;
    CHECK(rd(NO_START) == -1 && s_inits == 1, "a read that does not start restarts the bus");
    CHECK(rd(OK) == 0, "the read after it");

    s_inits = 0; s_free = 0;
    CHECK(rd(OK) == -1 && s_inits == 0, "bus in use by another task: no read, and nothing is restarted under it");
    s_free = 1;
    CHECK(imu_i2c_recover() == 0 && s_inits == 1 && !s_locked, "recovery asked by the IMU watch");

    printf("i2c: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
