/**
 * @file  sitl_phone.c
 * @brief The phone: what the app sends (heartbeat on the ground, sticks at 25 Hz in flight, commands) and what it gets back. Commands
 *        take the real way: app_link, AppTask, flight core, ACK.
 */
#include "sitl.h"
#include "app_link.h"
#include "app_time.h"
#include "fc_core.h"
#include "proto_v2.h"
#include "tlm_ble.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HEARTBEAT_MS 200u
#define RC_MS        40u
#define VELOCITY_MS  100u

phone_log_t    g_phone;
static uint8_t s_link, s_seq;
static int16_t s_stick[4];                           /* throttle, yaw, pitch, roll: the order of RC */
static int16_t s_velocity[4];                        /* of a program: as in VELOCITY */
static uint8_t s_drives;

void phone_init(void)
{
    memset(&g_phone, 0, sizeof g_phone);
    memset(s_stick, 0, sizeof s_stick);
    s_drives = 0u;
    appl_reset();
    appl_on_connect();
    tlm_ble_set_mtu(247u);
    tlm_ble_set_state(TLM_BLE_STREAMING);
    s_link = 1u;
}

/* second byte: the time of the phone in RC and HEARTBEAT (app_time.h), a number that grows in the others */
static uint8_t second_byte(uint8_t op)
{
    if (op == PV2_OP_RC || op == PV2_OP_HEARTBEAT) return (uint8_t)(1u + sitl_ms() / APT_STEP_MS % APT_STEPS);
    return ++s_seq;
}

uint8_t phone_send(uint8_t op, const void *p, uint8_t n)
{
    uint8_t b[APPL_CMD_MAX] = { op, second_byte(op) };
    if (!s_link) return b[1];
    if (n) memcpy(b + 2, p, n);
    appl_on_cmd_write(b, (uint16_t)(2u + n), sitl_ms());
    return b[1];
}
static void send(uint8_t op, const void *p, uint8_t n) { (void)phone_send(op, p, n); }

void phone_step(uint32_t ms)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    if (f.in_air) { if (ms % RC_MS == 0u) { uint8_t p[9] = { 0 }; memcpy(p, s_stick, 8u); send(PV2_OP_RC, p, sizeof p); } }
    else if (ms % HEARTBEAT_MS == 0u) send(PV2_OP_HEARTBEAT, NULL, 0u);
    if (s_drives && ms % VELOCITY_MS == 0u) send(PV2_OP_VELOCITY, s_velocity, sizeof s_velocity);
}

/* ------------------------------------------------------------ what comes back */
void phone_frame(const uint8_t *f, size_t n)
{
    const uint8_t *p = f + 4;
    if (n < 10u) return;
    if (f[2] == PV2_FT_ACK) {
        pv2_ack_t a;
        memcpy(&a, p, sizeof a);
        gateway_ack(&a);
        g_phone.ack_op = a.op; g_phone.ack_result = a.result; g_phone.ack_reason = a.reason;
        if (g_phone.verbose) printf("%8.2f  command 0x%02x: %s, reason %u\n", sitl_ms() * 1e-3, a.op, a.result ? "REFUSED" : "ok", a.reason);
    }
    if (f[2] == PV2_FT_EVENT) {
        pv2_event_hdr_t e;
        memcpy(&e, p, sizeof e);
        uint16_t code; int32_t arg;
        memcpy(&code, p + 1, 2u); memcpy(&arg, p + 3, 4u);
        if (code < 80u) g_phone.events[code]++;
        if (g_phone.verbose) printf("%8.2f  event %u, level %u, arg %d: %.*s\n", sitl_ms() * 1e-3, code, p[0], (int)arg, (int)p[7], (const char *)p + 8);
    }
    if (g_phone.verbose) fflush(stdout);
}

/* ------------------------------------------------------------ commands */
static const uint8_t k_arm[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 }, k_kill[4] = { 'K', 'I', 'L', 'L' };

static int fly(const char *name, const float *v, int n)
{
    if (!strcmp(name, "arm"))     { send(PV2_OP_ARM, k_arm, 2u); return 0; }
    if (!strcmp(name, "kill"))    { send(PV2_OP_KILL, k_kill, 4u); return 0; }
    if (!strcmp(name, "disarm"))  { send(PV2_OP_DISARM, NULL, 0u); return 0; }
    if (!strcmp(name, "land"))    { send(PV2_OP_LAND, NULL, 0u); return 0; }
    if (!strcmp(name, "hold"))    { send(PV2_OP_HOLD, NULL, 0u); return 0; }
    if (!strcmp(name, "takeoff")) {
        const uint16_t cm = (uint16_t)((n ? v[0] : 1.0f) * 100.0f + 0.5f);
        send(PV2_OP_TAKEOFF, &cm, 2u);
        return 0;
    }
    if (!strcmp(name, "mode") && n == 1) { const uint8_t m = (uint8_t)v[0]; send(PV2_OP_SET_MODE, &m, 1u); return 0; }
    if (!strcmp(name, "sticks") && (n == 4 || n == 0)) {
        for (int i = 0; i < 4; ++i) {
            const float x = n ? v[i] : 0.0f;
            s_stick[i] = (int16_t)((x > 1.0f ? 1.0f : x < -1.0f ? -1.0f : x) * 1000.0f);
        }
        return 0;
    }
    if (!strcmp(name, "guided") && n >= 1) { const uint8_t p[2] = { (uint8_t)(v[0] > 0.0f), (uint8_t)(n > 1 ? v[1] : 0.0f) }; send(PV2_OP_GUIDED, p, 2u); return 0; }
    if (!strcmp(name, "velocity")) {                  /* again and again, until one without numbers */
        s_drives = (uint8_t)(n > 0);
        for (int i = 0; i < 4; ++i) s_velocity[i] = (int16_t)lroundf((n > i ? v[i] : 0.0f) * (i < 3 ? 100.0f : 10.0f));
        return 0;
    }
    if (!strcmp(name, "move") && n >= 1) {
        static uint8_t id;
        struct __attribute__((packed)) { uint8_t id; int16_t cm[3], turn; uint16_t cms; } m;
        id = (uint8_t)(id % 255u + 1u);
        m.id = id; m.turn = (int16_t)lroundf((n > 3 ? v[3] : 0.0f) * 10.0f); m.cms = (uint16_t)lroundf((n > 4 ? v[4] : 0.0f) * 100.0f);
        for (int i = 0; i < 3; ++i) m.cm[i] = (int16_t)lroundf((n > i ? v[i] : 0.0f) * 100.0f);
        send(PV2_OP_MOVE, &m, sizeof m);
        return 0;
    }
    return -1;
}

static int break_it(const char *name, const float *v, int n)
{
    if (!strcmp(name, "wind") && n == 2)    { g_faults.wind[0] = v[0]; g_faults.wind[1] = v[1]; return 0; }
    if (!strcmp(name, "battery") && n == 1) { g_faults.cell_v = v[0]; return 0; }
    if (!strcmp(name, "motor") && n == 2 && v[0] >= 1.0f && v[0] <= (float)SITL_MOTORS) { g_faults.thrust[(int)v[0] - 1] = v[1]; return 0; }
    if (n != 1) return -1;
    const uint8_t on = (uint8_t)(v[0] > 0.0f);
    if (!strcmp(name, "phone"))   { s_link = on; return 0; }
    if (!strcmp(name, "tof"))     { g_faults.tof = on; return 0; }
    if (!strcmp(name, "flow"))    { g_faults.flow = on; return 0; }
    if (!strcmp(name, "compass")) { g_faults.compass = on; return 0; }
    return -1;
}

int phone_command(const char *line)
{
    char name[16];
    float v[5];
    const int n = sscanf(line, "%15s %f %f %f %f %f", name, &v[0], &v[1], &v[2], &v[3], &v[4]) - 1;
    if (n < 0) return 0;                                       /* an empty line */
    return fly(name, v, n) == 0 || break_it(name, v, n) == 0 ? 0 : -1;
}

const char *phone_help(void)
{
    return "pilot:    arm | takeoff [m] | land | hold | disarm | kill\n"
           "          mode 1 angle, 2 height hold, 3 position hold\n"
           "          sticks throttle yaw pitch roll, from -1 to 1; sticks alone = centred\n"
           "program:  guided 0|1 [radius m] | move forward left up [m] turn [deg, + left] speed [m/s]\n"
           "failures: phone 0|1 | tof 0|1 | flow 0|1 | compass 0|1\n"
           "          motor number thrust (0 stopped, 1 healthy) | battery volts per cell | wind north west, m/s\n"
           "          help | quit\n";
}
