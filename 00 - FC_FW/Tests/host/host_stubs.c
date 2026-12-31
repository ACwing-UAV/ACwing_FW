/* Host stubs: one record in RAM for cfg_store, expansion sensor bits. */
#include "cfg_store.h"
#include "ext_sens.h"
#include <string.h>
#include <stdint.h>

static uint8_t  s_rec[4096];
static uint32_t s_len;
static uint8_t  s_id;
int             g_flash_fail;
int             g_flash_writes;
void          (*g_flash_during)(void);      /* called while the record is being written */
uint16_t        g_ext_sensors;

uint32_t cfg_flash_read(uint8_t id, void *dst, uint32_t cap)
{
    if (!s_len || id != s_id) return 0u;
    memcpy(dst, s_rec, s_len < cap ? s_len : cap);
    return s_len;
}
int cfg_flash_write(uint8_t id, const void *d, uint32_t len)
{
    if (g_flash_fail || len > sizeof s_rec) return -1;
    memcpy(s_rec, d, len);
    s_len = len; s_id = id;
    g_flash_writes++;
    if (g_flash_during) g_flash_during();
    return 0;
}
void host_flash_erase(void) { s_len = 0u; }

uint16_t ext_sensors(void) { return g_ext_sensors; }

/* GNSS solution of the tests (g_ext_gnss_have = 0: none received) */
ext_gnss_t g_ext_gnss;
int        g_ext_gnss_have;
int ext_gnss_read(ext_gnss_t *g) { if (!g_ext_gnss_have) return 0; *g = g_ext_gnss; return 1; }
