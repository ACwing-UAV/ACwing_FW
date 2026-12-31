/**
 * @file  batt_board.c
 */
#include "batt_board.h"
#include "adc_meas.h"
#include "batt_task.h"
#include "board_pins.h"
#include "console.h"
#include "cur_sum.h"
#include "fc_core.h"
#include "motor_select.h"
#include "spsc.h"
#include "cmsis_os2.h"
#include <string.h>

static cur_sum_t s_cur;
static uint8_t   s_adc_ok;
static volatile float s_vref;                         /* for the console */
static volatile uint32_t s_esc_seq;                   /* odd: being written; 0: never */
static esc_current_t s_esc;

static uint8_t motors_still(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return (uint8_t)(!f.armed && !f.test_motor);
}

static void publish_escs(uint32_t now)
{
    batt_cfg_t c;
    batt_get_cfg(&c);
    s_esc_seq++;
    SPSC_BARRIER();
    for (unsigned i = 0; i < 2u; ++i) s_esc.amps[i] = s_cur.esc[i] / c.sens_v_per_a * c.scale_i;
    s_esc.ms = now;
    SPSC_BARRIER();
    s_esc_seq++;
}

int batt_board_esc(esc_current_t *out)
{
    const uint32_t n = s_esc_seq;
    if (!n || (n & 1u)) return -1;
    SPSC_BARRIER();
    const esc_current_t v = s_esc;
    SPSC_BARRIER();
    if (s_esc_seq != n) return -1;
    *out = v;
    return 0;
}

/* once per step of the battery task */
static int read_pins(float *vbat, float *cur)
{
    adc_meas_t m;
    if (adc_meas_read(&m) != 0) return -1;
    *vbat = m.vbat;
    *cur = cur_step(&s_cur, m.cur, motors_still(), BATT_TASK_PERIOD_MS);
    s_vref = m.vref;
    publish_escs(osKernelGetTickCount());
    return 0;
}

/* ESC A always: it supplies this board. ESC B only when a motor is on outputs 5 to 8 */
static uint8_t escs_used(void)
{
    const ml_now_t *const l = ml_now();
    uint8_t used = 1u;
    for (uint8_t m = 1u; m <= l->layout->n; ++m) if (ml_output(l, m) > 4u) used = 3u;
    return used;
}

void batt_board_start(const cal_set_t *saved)
{
    batt_task_cfg_t c;
    memset(&c, 0, sizeof c);
    c.batt.scale_v = saved->battery.scale_v;
    c.batt.scale_i = saved->battery.scale_i;
    c.batt.sens_v_per_a = BOARD_CUR_V_PER_A;
    c.batt.has_current = 1u;
    c.adc_read = read_pins;
    cur_init(&s_cur, escs_used(), BOARD_CUR_HIDDEN_A * BOARD_CUR_V_PER_A);
    s_adc_ok = (uint8_t)(adc_meas_init() == 0);
    batt_task_start(&c);
}

void batt_board_report(void)
{
    batt_state_t b;
    memset(&b, 0, sizeof b);
    batt_read(&b);
    console_str(!s_adc_ok ? "battery ADC FAILED" : !s_esc_seq ? "battery NO SAMPLES" : b.present ? "battery ok" : "battery none");
    console_kv("mv", (uint32_t)(b.vbat * 1000.0f));
    console_kv("cells", b.cells);
    console_kv("level", b.level);
    esc_current_t e;
    if (batt_board_esc(&e) == 0) {
        console_kd("esc_a", e.amps[0]);
        console_kd("esc_b", e.amps[1]);
    }
    console_kv("zero_a_uv", (uint32_t)(s_cur.zero[0] * 1e6f));
    console_kv("zero_b_uv", (uint32_t)(s_cur.zero[1] * 1e6f));
    console_kv("vref_mv", (uint32_t)(s_vref * 1000.0f));
    console_str("\r\n");
}
